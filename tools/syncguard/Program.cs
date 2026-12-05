// SyncGuard の同期検査 (A) だけを単独で回す CLI。CI (.github/workflows/ci.yml と
// mmd2gltf-unity-physics-importer の sync.yml) から使う。
//   複製の場所は env MMD_ENGINE_COPIES (`;` 区切り)。CI では SYNCGUARD_STRICT=1 で、
//   複製が見つからない・比較 0 件も失敗にする。
using System;

static class Program
{
    static int Main()
    {
        try { SyncGuard.RequireInSync(); return 0; }
        catch (InvalidOperationException e) { Console.Error.WriteLine(e.Message); return 1; }
    }
}
