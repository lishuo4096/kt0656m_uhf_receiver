"""Validate flash bounds, vectors, load permissions and checksums of the built artifacts."""
from pathlib import Path
import argparse,hashlib,json,struct
root=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser()
parser.add_argument('--build-dir',default='Debug')
args=parser.parse_args()
out=root/'EIDE/build'/args.build_dir
elf=(out/'UHF_MIC_RX.elf').read_bytes()
assert elf[:7]==b'\x7fELF\x01\x01\x01'
header=struct.unpack_from('<16sHHIIIIIHHHHHH',elf)
entry,phoff,shoff=header[4],header[5],header[6]
phsize,phnum,shsize,shnum=header[9],header[10],header[11],header[12]
loads=[]
for i in range(phnum):
    kind,offset,vaddr,paddr,filesz,memsz,flags,align=struct.unpack_from('<8I',elf,phoff+i*phsize)
    if kind!=1: continue
    assert flags&3!=3, 'Writable executable load segment'
    if filesz:
        assert 0x08000000<=paddr<paddr+filesz<=0x0801FE00, 'Load image overlaps configuration'
    loads.append((vaddr,paddr,filesz,memsz,flags))
sections=[struct.unpack_from('<10I',elf,shoff+i*shsize) for i in range(shnum)]
symbols={}
for section in sections:
    if section[1]!=2: continue
    stringtab=sections[section[6]]
    names=elf[stringtab[4]:stringtab[4]+stringtab[5]]
    for offset in range(section[4],section[4]+section[5],section[9]):
        name,value,size,info,other,index=struct.unpack_from('<IIIBBH',elf,offset)
        text=names[name:names.find(b'\0',name)].decode('ascii')
        symbols[text]=value
binary=(out/'UHF_MIC_RX.bin').read_bytes()
stack,reset=struct.unpack_from('<II',binary)
assert stack==0x20004000 and reset==entry and reset&1
for name,irq in [('USART3_4_IRQHandler',29),('DMA1_Channel1_IRQHandler',9),('EXTI4_15_IRQHandler',7)]:
    assert symbols[name]!=symbols['Default_Handler']
    assert struct.unpack_from('<I',binary,(16+irq)*4)[0]==symbols[name]
assert len(binary)<=0x1FE00
assert symbols['_end']+512<=stack-2048
upper=0
for line in (out/'UHF_MIC_RX.hex').read_text().splitlines():
    data=bytes.fromhex(line[1:]); assert line[0]==':' and sum(data)%256==0
    count,address,kind=data[0],int.from_bytes(data[1:3],'big'),data[3]
    if kind==4: upper=int.from_bytes(data[4:6],'big')<<16
    elif kind==0: assert 0x08000000<=upper+address<upper+address+count<=0x0801FE00
manifest={
    'project':'UHF_MIC_RX','hardware_tested':False,
    'flash_image_bytes':len(binary),'flash_config_start':'0x0801FE00',
    'static_ram_bytes':symbols['_ebss']-0x20000000,
    'heap_budget_bytes':512,'stack_budget_bytes':2048,
    'files':{p.name:{'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()}
        for p in [out/'UHF_MIC_RX.elf',out/'UHF_MIC_RX.hex',out/'UHF_MIC_RX.bin',out/'UHF_MIC_RX.map']}}
(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
print('PASS flash bounds, Cortex vectors, IRQ ownership, separate RX/RW load segments, Intel HEX checksums')
print(json.dumps({k:v for k,v in manifest.items() if k!='files'},indent=2))
