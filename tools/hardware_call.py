"""Run the installed MCU skill CLI with structured requests and retain bench evidence."""
from pathlib import Path
import datetime,json,subprocess,sys
root=Path(__file__).resolve().parents[1]
folder=root/'docs/hardware-2026-11-14'
folder.mkdir(parents=True,exist_ok=True)
name=sys.argv[1]
args={}
for arg in sys.argv[2:]:
    key,value=arg.split('=',1)
    try: value=json.loads(value)
    except json.JSONDecodeError: pass
    args[key]=value
stamp=datetime.datetime.now().strftime('%H%M%S_%f')
request=folder/f'{stamp}_{name}_request.json'
request.write_text(json.dumps(args,ensure_ascii=False,indent=2),encoding='utf-8')
node=Path.home()/'.cache/codex-runtimes/codex-primary-runtime/dependencies/node/bin/node.exe'
cli=Path.home()/'.codex/skills/codex-mcu-debug/scripts/cli.mjs'
result=subprocess.run([str(node),str(cli),name,'--input',str(request),'--cwd',str(root)],capture_output=True)
output=result.stdout.decode('utf-8',errors='replace')
error=result.stderr.decode('utf-8',errors='replace')
(folder/f'{stamp}_{name}_result.txt').write_text(output+'\n'+error,encoding='utf-8')
sys.stdout.buffer.write((output+error).encode('utf-8'))
sys.exit(result.returncode)
