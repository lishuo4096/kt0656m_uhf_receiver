"""Reproducible GCC build using the checked-in EIDE source list. Does not flash hardware."""
from pathlib import Path
import argparse, concurrent.futures, json, os, shutil, subprocess, sys
root=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser()
parser.add_argument('--amp-test',action='store_true',help='Boot with PA4/PDB high; separate AmpTest output')
parser.add_argument('--rssi-test',action='store_true',help='Build binary UART4 TX DMA ordinary-RSSI telemetry test firmware')
parser.add_argument('--gcc',default=os.environ.get('ARM_GCC',str(Path.home()/'.eide/tools/gcc_arm/bin/arm-none-eabi-gcc.exe')))
args=parser.parse_args()
gcc=shutil.which(args.gcc) or args.gcc
if not Path(gcc).exists(): sys.exit('Set ARM_GCC or --gcc to arm-none-eabi-gcc')
tools=Path(gcc).parent
variant='RssiTest' if args.rssi_test else ('AmpTest' if args.amp_test else 'Debug')
out=root/'EIDE/build'/variant
out.mkdir(parents=True,exist_ok=True)
project_json=root/'EIDE/.eide/eide.json'
if project_json.exists():
    p=json.loads(project_json.read_text(encoding='utf-8-sig'))
else:
    sys.path.insert(0,str(root/'EIDE/build/python-deps'))
    try: import yaml
    except ImportError: sys.exit('EIDE YAML configuration requires PyYAML (install into EIDE/build/python-deps)')
    p=yaml.safe_load((root/'EIDE/.eide/eide.yml').read_text(encoding='utf-8-sig'))
def files(folder):
    for f in folder.get('files',[]): yield f['path']
    for child in folder.get('folders',[]): yield from files(child)
sources=sorted({(root/'EIDE'/s).resolve() for s in files(p['virtualFolder']) if s.endswith(('.c','.s'))})
includes=['Core/INC','Drivers/CMSIS/Include','Drivers/PY32F071_HAL_Driver/Inc','Drivers/CMSIS/Device/PY32F071/Include']
common=['-mcpu=cortex-m0plus','-mthumb','-Os','-g3','-ffunction-sections','-fdata-sections','-DPY32F071xB','-DUSE_HAL_DRIVER']
if args.amp_test: common+=['-DRX_BENCH_AMP_ON=1']
if args.rssi_test: common+=['-DRX_RSSI_STREAM=1']
common += ['-I'+str(root/d) for d in includes]
def compile(src):
    rel=src.relative_to(root)
    obj=out/('_'.join(rel.parts)+'.o')
    cmd=[gcc,*common,'-c',str(src),'-o',str(obj)]
    if src.suffix=='.c': cmd+=['-std=c11','-Wall','-Wextra','-Wshadow','-Wformat=2','-fstack-usage']
    result=subprocess.run(cmd,capture_output=True,text=True,errors='replace')
    return obj,result
results=[]
with concurrent.futures.ThreadPoolExecutor(max_workers=min(8,os.cpu_count() or 1)) as pool:
    for obj,result in pool.map(compile,sources):
        results.append((obj,result))
        if result.stdout: print(result.stdout,end='')
        if result.stderr: print(result.stderr,end='')
if any(r.returncode for _,r in results): sys.exit(1)
elf=out/'UHF_MIC_RX.elf'
cmd=[gcc,*common,'--specs=nosys.specs','--specs=nano.specs','-T'+str(root/'EIDE/PY32F071K1BU6.ld'),
     '-Wl,--gc-sections','-Wl,-Map='+str(out/'UHF_MIC_RX.map'),'-Wl,--print-memory-usage',
     *[str(o) for o,_ in results],'-o',str(elf),'-lm']
subprocess.run(cmd,check=True)
suffix='.exe' if os.name=='nt' else ''
for fmt,ext in [('ihex','hex'),('binary','bin')]:
    subprocess.run([str(tools/('arm-none-eabi-objcopy'+suffix)),'-O',fmt,str(elf),str(out/('UHF_MIC_RX.'+ext))],check=True)
subprocess.run([str(tools/('arm-none-eabi-size'+suffix)),str(elf)],check=True)
if args.rssi_test:
    dist=root/'dist'; dist.mkdir(exist_ok=True)
    for ext in ('hex','bin','elf'):
        shutil.copy2(out/('UHF_MIC_RX.'+ext),dist/('UHF_MIC_RX_RSSI_TEST.'+ext))
print(f'Built {len(sources)} source files: {elf}')
