"""Compile and run actual application/console/config/KT C against fault-injecting HAL doubles."""
from pathlib import Path
import shutil,subprocess
root=Path(__file__).resolve().parents[1]
out=root/'EIDE/build/host'
out.mkdir(parents=True,exist_ok=True)
for p in (root/'Core/INC').glob('*.h'): shutil.copy2(p,out/p.name)
for p in (root/'tests/host').glob('*.h'): shutil.copy2(p,out/p.name)
sources=['rx_app.c','console.c','rx_config.c','kt0656m_driver.c']
for name in sources: shutil.copy2(root/'Core/SRC'/name,out/name)
gcc=shutil.which('gcc')
if not gcc: raise SystemExit('Host GCC is required for fault-injection tests')
exe=out/'tests.exe'
subprocess.run([gcc,'-std=c11','-O1','-g','-Wall','-Wextra','-Werror','-Wno-int-to-pointer-cast',
    '-ffunction-sections','-fdata-sections','-Wl,--gc-sections','-I'+str(out),
    *[str(out/name) for name in sources],str(root/'tests/host/test_main.c'),'-o',str(exe)],check=True)
subprocess.run([str(exe)],check=True)
