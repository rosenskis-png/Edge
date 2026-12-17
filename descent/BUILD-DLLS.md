# Reproduce the four Windows game bridges

The source snapshot is `7071c29be84aefbdb8446ad2a36dd64548b4f1c3` on codex/pc-launch.
A clean detached checkout on the build PC reproduced all four installed SHA-256 values below.
The Unreal project stays outside this repository.

Use Windows x64, rustc 1.100.1 (20ddd01716a87c0fcf06ae4752d85a4abc15bcdf),
cargo 1.100.1 (3acc79c0c), LLVM 23.1.5, x86_64-pc-windows-msvc,
VS Community 18 MSVC 14.52.37025, Windows SDK 10.0.26100.0, and Python 3.
Start in the Git repository in PowerShell. Use a fresh checkout path.

```powershell
git worktree add --detach ..\EdgeBridgeCheck 7071c29be84aefbdb8446ad2a36dd64548b4f1c3
Set-Location ..\EdgeBridgeCheck
cargo fetch --locked
python -B descent\rebuild_dlls.py descent
python -B descent\rebuild_dlls.py willow
python -B descent\rebuild_dlls.py terrain
python -B descent\rebuild_dlls.py granite
Get-FileHash -Algorithm SHA256 target\bridge-review\edge_*.dll
```

One command builds all four with `python -B descent\rebuild_dlls.py all`.
The default output is isolated. For an explicit installation with Unreal closed, append
`--out C:\Ski\Unreal\EdgeGame\Binaries\Win64` to a build command.
Each cargo invocation runs `cargo build --locked --offline --release -p edge-descent --lib` in a disposable copy.

| Output | Sources relative to descent | SHA-256 |
| --- | --- | --- |
| edge_descent.dll | dll-sources/descent and dll-sources/single.rs | `1db3ecd33b4bc800038f772b79becb2e6ff0e2b897301811b897675c5f72f552` |
| edge_willow.dll | dll-sources/willow and dll-sources/single.rs | `b44a926a1bebbb5104848a45663e412298d6fe7f32ab31ee8c7cf6fe34c0e86d` |
| edge_terrain.dll | src including bridge.rs, course.rs, lib.rs and single.rs | `7475cab075eaf0d9b28d950323555d95ec4d1863500abec47c470c2750b2f8d1` |
| edge_granite.dll | Terrain plus dll-sources/conditions.rs inserted by rebuild_dlls.py before the live step | `c3735e180d090407d3ad08c01945230dab168d388a5a794dfd560a1dc7740fd0` |

## Linker metadata

An ordinary MSVC relink changes the COFF timestamp, three debug directory timestamps and the
16-byte CodeView ID. The script restores those original values after linking and checks the
entire historical digest before writing each output. It leaves instructions and program data
untouched. The IDs refer to the historical PDBs. For debugging a new build keep the raw linker
output and its matching new PDB together. A different toolchain or source revision can fail the
digest check. This procedure is for reviewing historical bridges and installs no solver in Cottonwood.
