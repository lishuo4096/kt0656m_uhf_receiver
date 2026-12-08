"""Synchronise EIDE's source list and McuStudio's board pin configuration."""
from pathlib import Path
import json
root=Path(__file__).resolve().parents[1]
path=root/'EIDE/.eide/eide.json'
p=json.loads(path.read_text(encoding='utf-8-sig'))
def find(folder,name):
    if folder['name']==name: return folder
    for child in folder.get('folders',[]):
        result=find(child,name)
        if result is not None: return result
core=find(p['virtualFolder'],'Core')
known={f['path'] for f in core['files']}
for src in sorted((root/'Core/SRC').glob('*.c')):
    name='../Core/SRC/'+src.name
    if name not in known: core['files'].append({'path':name})
driver=find(p['virtualFolder'],'PY32F071_HAL_Driver')
name='../Drivers/PY32F071_HAL_Driver/Src/py32f071_hal_flash.c'
if not any(f['path']==name for f in driver['files']): driver['files'].append({'path':name})
path.write_text(json.dumps(p,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
path=root/'UHF_MIC_RX.mcustudio'
p=json.loads(path.read_text(encoding='utf-8-sig'))
values=p['data']['value']
values['GPIO.GPIO.body.PA2.mode.value']['value']='Input'
values.pop('GPIO.GPIO.body.PA2.level.value',None)
values.pop('GPIO.GPIO.body.PA2.speed.value',None)
if 'PA2;GPIO_Output' in values:
    values['PA2;GPIO_Input']=values.pop('PA2;GPIO_Output')
for row in p['data']['gpioBindings']['rows']:
    if row['pinName']=='PA2':
        row['alternates']=['GPIO_Input']; row['primarySignal']='GPIO_Input'
# EXTI settings belong to GPIO_EXTI, not the plain GPIO output table.
for pin in ['PA12','PB5']:
    values.pop(f'GPIO.GPIO.body.{pin}.mode.value',None)
    values.pop(f'GPIO.GPIO.body.{pin}.pull.value',None)
    values[f'GPIO.GPIO_EXTI.body.{pin}.pull.value']={'type':'global-value','order':91,'value':'NOPULL'}
# Generated GPIO output/EXTI mode handling is not trusted: the USER hooks in
# main.c/gpio.c below reassert the board's final settings after generated setup.
path.write_text(json.dumps(p,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
print('EIDE sources and McuStudio GPIO configuration synchronised.')
