// ===========================================================================
// Unity 非依存の検証ハーネス (UnityEngine 最小シムでビルドして実行)。
//   - 合成4シナリオ: 自由落下 / 接地 / Joint保持 / バネ振動
//   - modelA.pmx スモークテスト (実PMXの回帰検出)
//   - 静止押し出しの回帰テスト ((a)->(b)是正の退行番人)
// いずれか失敗で終了コード非0。modelA.pmx が無い環境では該当項目をスキップし pass 扱い。
//
// 実行例:
//   dotnet run -c Release
//   modelA.pmx のパスは環境変数 MMD_TEST_PMX で指定 (未指定なら既定パスを試し、無ければスキップ)。
// ===========================================================================
using System;
using System.IO;
using System.Linq;
using System.Diagnostics;
using System.Collections.Generic;
using BulletPhysics;
using BulletPhysics.Pmx;

static class Harness
{
    static int _fails = 0;
    // 計測用トグル (既定OFF=挙動不変)。env JSPLIT=1 でジョイントの split-impulse を全ワールドに適用。
    static readonly bool JSplit = Environment.GetEnvironmentVariable("JSPLIT") == "1";
    static readonly bool WarmS = Environment.GetEnvironmentVariable("WARMSTART") == "1";
    static readonly bool WarmA = Environment.GetEnvironmentVariable("WARMSTART_ANG") == "1";
    static readonly bool WarmOff = Environment.GetEnvironmentVariable("WARM_OFF") == "1";
    static readonly bool JointsFirst = Environment.GetEnvironmentVariable("JOINTS_FIRST") == "1";
    static PhysicsWorld Cfg(PhysicsWorld w) { if (float.TryParse(Environment.GetEnvironmentVariable("WARMFAC"), out var wf)) Joint.WarmStartFactor = wf; w.UseJointSplitImpulse = JSplit; if (WarmOff) { w.UseJointWarmStart = false; w.UseJointWarmStartAngular = false; } if (JointsFirst) w.SolveJointsFirst = true; if (float.TryParse(Environment.GetEnvironmentVariable("CWFAC"), out var cwf)) w.ContactWarmStartFactor = cwf; if (int.TryParse(Environment.GetEnvironmentVariable("LEVER"), out var lv)) Joint.LinearLeverMode = lv; if (Environment.GetEnvironmentVariable("MIXAXES") == "1") Joint.AngularMixedAxes = true; return w; }

    static int Main()
    {
        Console.WriteLine("=== Unity Bullet 物理 検証ハーネス ===");
        // 合成シナリオは 60Hz・2サブを明示 (エンジン既定=30Hz・1サブとは別に、
        // 既存シナリオの軌道を従来基準のまま検証するため)。
        FreeFall();
        GroundRest();
        JointHold();
        SpringPendulum();

        SmokeTestIaPmx();
        RegressionStaticPush();
        KinematicInterpRegression();
        KinematicDrivePathUnification();
        CollisionPairCacheRegression();
        ManifoldRefreshSignRegression();
        BoxRestHeightRegression();

        Console.WriteLine(_fails == 0 ? "\n=== 全 PASS ===" : $"\n=== {_fails} 件 FAIL ===");
        return _fails == 0 ? 0 : 1;
    }

    // ---- 合成4シナリオ (60Hz・2サブ明示) ----
    static PhysicsWorld World60() =>
        Cfg(new PhysicsWorld { Gravity = new Vec3(0, -9.8f, 0), SubSteps = 2, FixedTimeStep = 1f / 60f, SolverIterations = 10 });

    static RigidBody Dyn(CollisionShape s, float m, Vec3 p)
    {
        var b = new RigidBody(s) { Mode = PhysicsMode.Dynamic, Group = 0, CollisionMask = 0xFFFF };
        b.SetMassProps(m); b.WorldTransform = new RigidTransform(Quat.Identity, p); return b;
    }
    static RigidBody Kin(CollisionShape s, Vec3 p)
    {
        var b = new RigidBody(s) { Mode = PhysicsMode.BoneFollow, Group = 0, CollisionMask = 0xFFFF };
        b.WorldTransform = new RigidTransform(Quat.Identity, p); b.SetMassProps(0f); return b;
    }

    static void FreeFall()
    {
        var w = World60();
        var b = Dyn(new SphereShape(0.5f), 1, new Vec3(0, 10, 0)); w.AddBody(b);
        for (int i = 0; i < 60; i++) w.StepSimulation(1f / 60f);
        Check("FreeFall (1s後 y≈5.1)", InRange(b.WorldTransform.Origin.y, 4f, 6f), $"y={b.WorldTransform.Origin.y:F3}");
    }

    static void GroundRest()
    {
        var w = World60();
        var f = Kin(new BoxShape(new Vec3(20, 1, 20)), new Vec3(0, -1, 0)); w.AddBody(f);
        var b = Dyn(new SphereShape(0.5f), 1, new Vec3(0, 3, 0)); b.Friction = 0.5f; w.AddBody(b);
        for (int i = 0; i < 300; i++) w.StepSimulation(1f / 60f);
        float y = b.WorldTransform.Origin.y;
        // (b)方式では真の接触面 y≈0.50 に静止する。(a)方式はマージン分浮いて ~0.513 になるため、
        // 0.50 近傍の狭い許容で (a) への退行も検出する。
        Check("GroundRest (真接触 y≈0.50)", InRange(y, 0.49f, 0.51f), $"y={y:F4}");
    }

    static void JointHold()
    {
        var w = World60();
        var an = Kin(new BoxShape(new Vec3(0.3f, 0.3f, 0.3f)), new Vec3(0, 5, 0)); w.AddBody(an);
        var h = Dyn(new BoxShape(new Vec3(0.3f, 0.3f, 0.3f)), 1, new Vec3(0, 4, 0)); w.AddBody(h);
        w.AddJoint(Joint.FromPmx(JointType.Generic6Dof, an, h, new RigidTransform(Quat.Identity, new Vec3(0, 4.5f, 0)),
            Vec3.Zero, Vec3.Zero, Vec3.Zero, Vec3.Zero, Vec3.Zero, Vec3.Zero));
        for (int i = 0; i < 300; i++) w.StepSimulation(1f / 60f);
        Check("JointHold (ロック保持 y≈4.0)", InRange(h.WorldTransform.Origin.y, 3.5f, 4.5f), $"y={h.WorldTransform.Origin.y:F3}");
    }

    static void SpringPendulum()
    {
        var w = World60();
        var an = Kin(new SphereShape(0.2f), new Vec3(0, 5, 0)); w.AddBody(an);
        var bob = Dyn(new SphereShape(0.2f), 1, new Vec3(0, 4, 0)); w.AddBody(bob);
        w.AddJoint(Joint.FromPmx(JointType.Spring6Dof, an, bob, new RigidTransform(Quat.Identity, new Vec3(0, 4.5f, 0)),
            new Vec3(-2, -2, -2), new Vec3(2, 2, 2), new Vec3(1), new Vec3(-1), new Vec3(50, 50, 50), Vec3.Zero));
        float mn = 999f;
        for (int i = 0; i < 600; i++) { w.StepSimulation(1f / 60f); float y = bob.WorldTransform.Origin.y; if (i > 200) mn = Math.Min(mn, y); }
        Check("SpringPendulum (発散せず有限)", !float.IsNaN(mn) && mn > 0f && mn < 5f, $"minY={mn:F3}");
    }

    // ---- ブロードフェーズ候補ペアのキャッシュ回帰 ----
    // キャッシュは Group/CollisionMask/Mode が実行中に変わらないことを前提にする。
    // 壊れ方が静か(衝突しなくなるだけ)なので、無効化経路が生きていることをテストで守る。
    static void CollisionPairCacheRegression()
    {
        var w = new PhysicsWorld();
        RigidBody Mk(float x)
        {
            var b = new RigidBody(new SphereShape(0.5f)) { Mode = PhysicsMode.Dynamic, Group = 0, CollisionMask = 0xFFFF };
            b.SetMassProps(1f); b.WorldTransform = new RigidTransform(Quat.Identity, new Vec3(x, 0, 0)); return b;
        }
        w.AddBody(Mk(0)); w.AddBody(Mk(1));
        int p2 = w.DebugCollisionPairCount;                 // 2体 → 1ペア
        w.AddBody(Mk(2));
        int p3 = w.DebugCollisionPairCount;                 // AddBody が無効化 → 3ペアへ増える
        // マスク変更 + 明示的な無効化で候補が減ることを確認 (将来の実行時変更に備えた経路)。
        w.Bodies[2].CollisionMask = 0;
        w.InvalidateCollisionPairs();
        int p3masked = w.DebugCollisionPairCount;           // 3体目が誰とも当たらない → 1ペア
        bool ok = p2 == 1 && p3 == 3 && p3masked == 1;
        Check("候補ペアキャッシュ (追加で増える/無効化で反映)", ok, $"2体={p2}(期待1) 3体={p3}(期待3) マスク0後={p3masked}(期待1)");
    }

    // ---- 経路一致(駆動式)回帰 ----
    // ApplyKinematicTargets が全 BoneFollow 剛体に「bw * BodyOffsetFromBone」を設定することを独立計算と突き合わせる。
    // 2026-08-09 の hairfid 誤配置事故(手書き駆動式で offset 欠落→貫入系の数字が全て汚染)の再発防止。
    // 全経路(hairfid/HeadlessDriver/MmdPhysicsBehaviour)は本ヘルパ経由に統一済み。手書き駆動式を書いたら本テストでは守れない。
    static void KinematicDrivePathUnification()
    {
        string pmx = FindPmx();
        if (pmx == null) { Skip("駆動式統一テスト (PMX 未検出)"); return; }
        var model = PmxReader.LoadFile(pmx);
        var b = PmxPhysicsBuilder.Build(model);
        RigidTransform Pose(int i) => new RigidTransform(
            new Quat((float)Math.Sin(i * 0.1) * 0.3f, 0.1f, (float)Math.Cos(i * 0.2) * 0.2f, 1f).Normalized,
            new Vec3(i * 0.01f, 1f + i * 0.02f, -i * 0.005f));
        b.ApplyKinematicTargets(i => Pose(i));
        float maxErr = 0; int nFollow = 0;
        foreach (var link in b.BoneLinks)
        {
            if (link.Mode != PhysicsMode.BoneFollow || link.BoneIndex < 0) continue;
            nFollow++;
            var expect = Pose(link.BoneIndex) * link.BodyOffsetFromBone;
            var got = link.Body.KinematicTarget;
            maxErr = Math.Max(maxErr, (got.Origin - expect.Origin).Length);
            float qd = Math.Abs(got.Rotation.x * expect.Rotation.x + got.Rotation.y * expect.Rotation.y + got.Rotation.z * expect.Rotation.z + got.Rotation.w * expect.Rotation.w);
            maxErr = Math.Max(maxErr, Math.Abs(1f - qd));
        }
        // 許容 1e-6: 正規化クォータニオン内積の浮動小数ノイズ(~1e-7)のみ許す。offset欠落なら数十〜数百の誤差になる。
        Check("駆動式統一 (KinematicTarget=bw*offset 共通ヘルパ)", nFollow > 0 && maxErr < 1e-6f, $"BoneFollow={nFollow} maxErr={maxErr:E2}");
    }

    // ---- modelA.pmx スモークテスト ----
    // 閾値は現在の実測に余裕を持たせた値:
    //   maxSpeed: 実測 ~19 (爆発時は数百〜NaN) → 100 (約5×)
    //   stepMax : 実測 ~3-10ms (ハング時は数千〜57000ms) → 50ms (JIT分を除いた定常。約5-15×)
    //   EPA上限hit: 実測 0 (暴走の番人) → 0
    static void SmokeTestIaPmx()
    {
        string pmx = FindPmx();
        if (pmx == null) { Skip("modelA.pmx スモークテスト (PMX 未検出)"); return; }

        GjkEpa.EpaIterCapHits = 0; GjkEpa.EpaFaceCapHits = 0;
        var model = PmxReader.LoadFile(pmx);
        var b = PmxPhysicsBuilder.Build(model);
        var w = Cfg(b.World); w.Gravity = new Vec3(0, -98f, 0); // 既定 (30Hz・1サブ) のまま
        var dyn = w.Bodies.Where(r => !r.IsStaticOrKinematic).ToList();

        // 全動的剛体の初期位置を控え、静止(重力のみ)でのドリフト(初期位置からの最大変位)を追う。
        // ※既存スモークは maxSpeed<=100 のみで、髪が bind から大きく垂れる/暴れる不具合
        //   (maxDrift~8) を見逃していた。以後は maxDrift も常設で計測する。
        var initPos = dyn.Select(r => r.WorldTransform.Origin).ToArray();

        bool badNum = false; float maxSpeed = 0f; double stepMaxSteady = 0; float maxDrift = 0f; string driftName = "";
        for (int i = 0; i < 300; i++)
        {
            var sw = Stopwatch.StartNew();
            w.StepSimulation(w.FixedTimeStep);
            sw.Stop();
            if (i >= 5) stepMaxSteady = Math.Max(stepMaxSteady, sw.Elapsed.TotalMilliseconds); // 先頭は JIT 暖機
            for (int k = 0; k < dyn.Count; k++)
            {
                var r = dyn[k];
                var o = r.WorldTransform.Origin; var v = r.LinearVelocity;
                if (IsBad(o.x) || IsBad(o.y) || IsBad(o.z) || IsBad(v.x) || IsBad(v.y) || IsBad(v.z)) badNum = true;
                float sp = v.Length; if (sp > maxSpeed) maxSpeed = sp;
                float dr = (o - initPos[k]).Length; if (dr > maxDrift) { maxDrift = dr; driftName = r.Name; }
            }
        }
        long epaHits = GjkEpa.EpaIterCapHits + GjkEpa.EpaFaceCapHits;
        bool ok = !badNum && maxSpeed <= 100f && epaHits == 0 && stepMaxSteady <= 50.0;
        Check("modelA.pmx スモーク (NaN/爆発/EPA暴走/遅延なし)", ok,
            $"NaN/Inf={badNum} maxSpeed={maxSpeed:F1}(<=100) EPAhit={epaHits}(=0) stepMax={stepMaxSteady:F2}ms(<=50)");
        // 静止ドリフトの2段判定 (2026-08-09, MMD突合で 7.95=仕様と確定後に格上げ)。
        // MMDの髪は静区間でも最大12.89動く(FK-rest基準)。正当な自由スイングは通し、真の爆散だけ赤にする。
        //   FAIL: maxDrift>=15.0 (MMD静区間最大12.89+余裕)。真の爆散(旧20+〜NaN)を捕捉。
        //   WARN: maxDrift>=10.0 で値を明示 (8→12 のじわ悪化の兆しを拾う帯。合否には非影響)。
        // 現状 warm(0.85)=~7.95 は両方クリア (warm無効=WARM_OFF で~8.17, これもクリア)。
        Check("modelA.pmx 静止ドリフト (爆散番人, <15)", maxDrift < 15.0f,
            $"maxDrift={maxDrift:F2} (最大: {driftName}) / FAIL>=15 WARN>=10 / MMD静区間最大12.89=仕様");
        if (maxDrift >= 10.0f && maxDrift < 15.0f)
            Note("modelA.pmx 静止ドリフト WARN", $"maxDrift={maxDrift:F2} >=10 じわ悪化の兆し (合否には非影響)");
    }

    // ---- 静止押し出しの回帰テスト ----
    // 重力0・1ステップで「Distance>0 (非貫入) かつ 法線インパルス≠0」の接触が 0 件であること。
    // (a)方式だと非貫入接触に押し出しインパルスが乗る。(b)是正の退行番人。
    static void RegressionStaticPush()
    {
        string pmx = FindPmx();
        if (pmx == null) { Skip("静止押し出し回帰 (PMX 未検出)"); return; }

        var model = PmxReader.LoadFile(pmx);
        var b = PmxPhysicsBuilder.Build(model);
        var w = Cfg(b.World); w.Gravity = Vec3.Zero; w.SubSteps = 1; w.FixedTimeStep = 1f / 30f;
        var dump = new List<(string a, string b, float dist, float ni)>();
        w.DebugContacts = dump;
        w.StepSimulation(w.FixedTimeStep);

        int pushed = dump.Count(x => x.dist > 0f && Math.Abs(x.ni) > 1e-8f);
        var worst = dump.Where(x => x.dist > 0f && Math.Abs(x.ni) > 1e-8f)
                        .OrderByDescending(x => Math.Abs(x.ni)).Take(3).ToList();
        string detail = worst.Count == 0 ? "" : "  例:" + string.Join(", ", worst.Select(x => $"{x.a}×{x.b}(d={x.dist:F4},ni={x.ni:F4})"));
        Check("静止押し出し回帰 (非貫入インパルス0件)", pushed == 0, $"件数={pushed}{detail}");
    }

    // ---- キネマティック補間の経路回帰 ----
    // 1体を1フレーム(1/30)で x:0→1 へ動かすと、実効刻みの分割方法に依らず
    // フレーム内を等速移動し、残存速度は 30.0 になるべき (30fps入力の正しい細分)。
    // 修正前は FTS=1/60/1/120 の accumulator 経路で 0.0 になっていた (即ジャンプ→停止)。
    static void KinematicInterpRegression()
    {
        var cfgs = new (float fts, int sub)[]
        {
            (1f / 30f, 1), (1f / 30f, 2), (1f / 30f, 4), (1f / 60f, 1), (1f / 120f, 1),
        };
        foreach (var (fts, sub) in cfgs)
        {
            var w = Cfg(new PhysicsWorld { Gravity = Vec3.Zero, SolverIterations = 10, FixedTimeStep = fts, SubSteps = sub });
            var k = new RigidBody(new BoxShape(new Vec3(0.5f, 0.5f, 0.5f))) { Mode = PhysicsMode.BoneFollow };
            k.SetMassProps(0f); k.WorldTransform = new RigidTransform(Quat.Identity, Vec3.Zero); w.AddBody(k);
            k.KinematicTarget = new RigidTransform(Quat.Identity, new Vec3(1, 0, 0));
            w.StepSimulation(1f / 30f);
            float vx = k.LinearVelocity.x;
            Check($"Kinematic補間 (FTS=1/{1f / fts:F0} Sub{sub}) 残存velx≈30", Math.Abs(vx - 30f) < 1e-2f, $"velx={vx:F3} x={k.WorldTransform.Origin.x:F3}");
        }
    }

    // ---- 接触点の再計算 (Refresh) の符号回帰 (Issue #4) ----
    // 法線は A→B、Distance は「すき間 = 正 / 重なり = 負」。姿勢を動かさずに Refresh を呼んだら、
    // ナローフェーズが出した Distance と同じ値に戻るはず。以前は btPersistentManifold の式を
    // 法線 B→A の約束のまま写していて、符号が逆になっていた。
    static void ManifoldRefreshSignRegression()
    {
        bool saved = PersistentManifold.BulletManifoldPoints;
        try
        {
            foreach (bool bullet in new[] { true, false })
            {
                PersistentManifold.BulletManifoldPoints = bullet;
                string path = bullet ? "Bullet式" : "旧式";
                foreach (float gap in new[] { 0.004f, -0.004f })
                {
                    string kind = gap > 0 ? "すき間" : "重なり";
                    var sph = new SphereShape(1f);
                    var box = new BoxShape(new Vec3(1, 1, 1));
                    var cap = new CapsuleShape(1f, 1f);   // 軸は Y。x 方向の表面までは 1
                    RefreshSign($"球×球 {kind} {path}", sph, sph, gap);
                    RefreshSign($"球×箱 {kind} {path}", sph, box, gap);
                    RefreshSign($"箱×球 {kind} {path}", box, sph, gap);
                    RefreshSign($"球×カプセル {kind} {path}", sph, cap, gap);
                    RefreshSign($"カプセル×球 {kind} {path}", cap, sph, gap);
                    RefreshSign($"カプセル×カプセル {kind} {path}", cap, cap, gap);
                    RefreshSign($"カプセル×箱 {kind} {path}", cap, box, gap);
                    RefreshSign($"箱×カプセル {kind} {path}", box, cap, gap);
                    if (gap < 0) RefreshSign($"箱×箱 {kind} {path}", box, box, gap, 0.3f);   // GJK+EPA は重なりだけ返す
                }
            }
        }
        finally { PersistentManifold.BulletManifoldPoints = saved; }
    }

    // どの形状も x 方向の半径が 1 なので、中心を 2+gap 離すと表面の距離が gap になる。
    // offset: 箱×箱は面がぴったり揃うと GJK が 0 点を返す (符号とは別の話) ので、横へずらす。
    static void RefreshSign(string name, CollisionShape sa, CollisionShape sb, float gap, float offset = 0f)
    {
        var a = Dyn(sa, 1, Vec3.Zero);
        var b = Dyn(sb, 1, new Vec3(2f + gap, offset, offset * 0.7f));
        var found = new List<ContactPoint>();
        GjkEpa.Detect(a, b, found);
        var m = new PersistentManifold(a, b);
        foreach (var cp in found) m.AddPoint(cp);
        int before = m.Points.Count;
        m.Refresh();
        bool ok = before > 0 && m.Points.Count == before
               && m.Points.All(cp => Math.Abs(cp.Distance - gap) < 1e-4f);
        Check($"Refresh の符号 ({name})", ok,
            $"点数={before}→{m.Points.Count} 期待={gap:F4} 実際=[{string.Join(", ", m.Points.Select(cp => cp.Distance.ToString("F4")))}]");
    }

    // ---- 床に置いた箱の高さ (Issue #4) ----
    // 箱は、床や下の箱の表面で止まるはず。次のどちらでも支えの角の点を失って沈む:
    //   - Refresh の符号が逆 (平たい箱が 1/30秒・4分割で 0.227 まで沈んだ)
    //   - SymmetricBreakingDistance = true (箱×箱は 1 ステップに 1 点しか見つからないので、
    //     残りの角の点が「確認されなかった深い点」として捨てられる)
    static void BoxRestHeightRegression()
    {
        var flat = new Vec3(1f, 0.3f, 1f);
        var cube = new Vec3(0.5f, 0.5f, 0.5f);

        BoxRest("平たい箱", flat, 1f / 30f, 4, 0f, 1f);
        BoxRest("平たい箱", flat, 1f / 30f, 2, 0f, 1f);
        BoxRest("平たい箱", flat, 1f / 60f, 1, 0f, 1f);
        BoxRest("立方体", cube, 1f / 30f, 4, 0f, 2f);
        BoxRest("傾けて落とした箱", flat, 1f / 30f, 4, 0.35f, 1.6f);
        BoxRest("箱の2段重ね", flat, 1f / 30f, 4, 0f, 0.5f, 1.4f);
    }

    // 箱を heights の高さから落として 20 秒動かし、最後の 5 秒間ずっと正しい高さにいるかを見る。
    // (粗い刻みでは、着地の揺れが収まるまで 10 秒ほどかかる)
    // 摩擦を付けるのは、0 (既定) だと重ねた箱が滑り落ち、沈みと区別できないため。
    static void BoxRest(string name, Vec3 half, float dt, int sub, float tilt, params float[] heights)
    {
        var w = Cfg(new PhysicsWorld { Gravity = new Vec3(0, -98f, 0), FixedTimeStep = dt, SubSteps = sub });
        var floor = Kin(new BoxShape(new Vec3(20, 1, 20)), new Vec3(0, -1, 0));
        floor.Friction = 0.5f; w.AddBody(floor);
        var boxes = new List<RigidBody>();
        foreach (var h in heights)
        {
            var b = Dyn(new BoxShape(half), 1, new Vec3(0, h, 0));
            b.Friction = 0.5f;
            if (tilt != 0f)
                b.WorldTransform = new RigidTransform(
                    new Quat(0, 0, (float)Math.Sin(tilt / 2), (float)Math.Cos(tilt / 2)), b.WorldTransform.Origin);
            w.AddBody(b); boxes.Add(b);
        }

        int steps = (int)Math.Round(20f / dt);
        float worst = 0f;
        for (int i = 0; i < steps; i++)
        {
            w.StepSimulation(dt);
            if (i < steps * 3 / 4) continue;
            for (int k = 0; k < boxes.Count; k++)
            {
                float err = Math.Abs(boxes[k].WorldTransform.Origin.y - half.y * (2 * k + 1));
                worst = float.IsNaN(err) ? float.PositiveInfinity : Math.Max(worst, err);
            }
        }
        Check($"床の箱の高さ ({name} 1/{Math.Round(1f / dt)}秒・{sub}分割)", worst < 0.002f, $"ずれの最大={worst:F4} (<0.002)");
    }

    // ---- PMX 検出 ----
    static string FindPmx()
    {
        var env = Environment.GetEnvironmentVariable("MMD_TEST_PMX");
        if (!string.IsNullOrEmpty(env) && File.Exists(env)) return env;
        // 既定候補 (存在すれば使用)。
        string def = TestData.PmxPath();
        return File.Exists(def) ? def : null;
    }

    // ---- ユーティリティ ----
    static bool IsBad(float f) => float.IsNaN(f) || float.IsInfinity(f);
    static bool InRange(float v, float lo, float hi) => !float.IsNaN(v) && v > lo && v < hi;

    static void Check(string name, bool ok, string detail)
    {
        Console.WriteLine($"  [{(ok ? "PASS" : "FAIL")}] {name}  ({detail})");
        if (!ok) _fails++;
    }
    static void Skip(string name) => Console.WriteLine($"  [SKIP] {name}");
    // 既知の問題を常設で計測・追跡するための情報項目 (合否には影響しない)。
    static void Note(string name, string detail) => Console.WriteLine($"  [NOTE] {name}  ({detail})");
}
