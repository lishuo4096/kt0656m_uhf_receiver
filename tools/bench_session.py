"""Keep the MCU skill MCP adapter alive for an entire serial bench sequence."""
from pathlib import Path
import json,subprocess,sys,datetime
sys.stdout.reconfigure(encoding='utf-8',errors='replace')
root=Path(__file__).resolve().parents[1]
folder=Path(sys.argv[1]).resolve().parent
folder.mkdir(parents=True,exist_ok=True)
node=Path.home()/'.cache/codex-runtimes/codex-primary-runtime/dependencies/node/bin/node.exe'
cli=Path.home()/'.codex/skills/codex-mcu-debug/scripts/cli.mjs'
p=subprocess.Popen([str(node),str(cli),'--mcp'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,encoding='utf-8')
results=[]
try:
    for i,request in enumerate(json.loads(Path(sys.argv[1]).read_text(encoding='utf-8')),1):
        rpc={'jsonrpc':'2.0','id':i,'method':'tools/call','params':request}
        p.stdin.write(json.dumps(rpc)+'\n');p.stdin.flush()
        while True:
            line=p.stdout.readline()
            if not line: raise RuntimeError('MCP adapter exited: '+p.stderr.read())
            response=json.loads(line)
            if response.get('id')==i: break
        value=response.get('result',{})
        for item in value.get('content',[]):
            if item.get('type')=='text':
                try: value=json.loads(item['text'])
                except json.JSONDecodeError: pass
        results.append({'request':request,'response':value})
        print(json.dumps(value,ensure_ascii=False),flush=True)
finally:
    (folder/(datetime.datetime.now().strftime('%H%M%S_%f')+'_batch.json')).write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
    p.stdin.close();p.wait(timeout=15)
