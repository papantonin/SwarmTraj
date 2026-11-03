"""Render this revision's component graph from its documented Mermaid subset."""
from pathlib import Path
from datetime import datetime
import hashlib, json, re, shutil, subprocess, textwrap
root=Path(__file__).resolve().parents[1]
doc=root/'docs/architecture.md'
revision=re.search(r'Updated (\d{4}-\d{2}-\d{2})\.',doc.read_text())[1]
mermaid=re.search(r'```mermaid\n(.*?)\n```',doc.read_text(),re.S)[1]
nodes={};edges=[]
for line in mermaid.splitlines()[1:]:
    match=re.fullmatch(r'\s*(\w+)[\[{]"(.*?)"[\]}]\s*',line)
    if match:nodes[match[1]]=match[2];continue
    match=re.fullmatch(r'\s*(\w+)\s+(-->|-\.)(?:\|([^|]+)\||\s+(.+?)\s+\.->)?\s*(\w+)\s*',line)
    if not match:raise ValueError('Unrecognized graph line: '+line)
    edges.append((match[1],match[5],match[3] or match[4] or '',match[2]=='-.'))
assert all(a in nodes and b in nodes for a,b,_,_ in edges)
groups=[('inputs','PYTHON | Mission and aircraft inputs','#e8f2fb', ['Request','Profiles','Bind','Policy','Archive']),
 ('planning','C++20 | Offline planning and full-horizon validation','#e8f5ec',['Proposals','Validate','Catalogs','Search','Recheck','Failure','OwnPlan']),
 ('local','POINT-MASS EXECUTION | Own aircraft only','#e8f2fb',['Local','Motion','Audit']),
 ('gazebo','OPTIONAL PX4 / GAZEBO | Separate model and acceptance','#fff2df',['Gate','Spatial','Runtime','Flight','Completion']),
 ('compact','EXPERIMENTAL COMPACT PX4 / GAZEBO | Bounded single-aircraft trials','#fff2df',['CompactGate','CompactSpatial','CompactWarm','CompactFlight','CompactObserve']),
 ('physics','EXPERIMENTAL PHYSICS | Separate from production planning','#f1eafa',['BenchBind','ForceBench','Compact']),
 ('future','FUTURE WORK | Not implemented','#f4f4f4',['Limits'])]
assert set(nodes)=={n for _,_,_,ids in groups for n in ids}|{'Results'}
def label(text,width=43):return json.dumps('\n'.join(textwrap.wrap(text,width=width)))
lines=['// Same component graph as docs/architecture.md; update both together.',
 'digraph SwarmTraj {',
 'graph [rankdir=TB, newrank=true, bgcolor="white", fontname="DejaVu Sans", fontsize=20, labelloc=t, label="SwarmTraj architecture | REVISION_DATE\\nRequired C++ engine, Python interface and independent audits", nodesep=0.3, ranksep=0.5, pad=0.25];'.replace('REVISION_DATE',revision),
 'node [shape=box, style="rounded,filled", fillcolor="white", color="#546575", fontname="DejaVu Sans", fontsize=11, margin="0.12,0.09"];',
 'edge [color="#526576", fontname="DejaVu Sans", fontsize=9, arrowsize=0.7];']
for key,title,color,ids in groups:
    lines += [f'subgraph cluster_{key} {{',f'label={json.dumps(title)}; fontsize=13; style="rounded,filled"; fillcolor="{color}"; color="#bac5ce";']
    for identifier in ids:
        shape='diamond' if identifier=='Policy' else 'box'
        lines.append(f'{identifier} [label={label(nodes[identifier],18 if identifier=='Policy' else 43)},shape={shape}];')
    lines.append('}')
lines += [f'Results [label={label(nodes["Results"],50)},fillcolor="#edf0f4"];','{rank=same;Local;Gate;}']
for a,b,text,dotted in edges:
    attrs=[]
    if text:attrs.append('label='+label(text,23))
    if dotted:attrs.append('style=dashed')
    if (a,b) in [('Archive','Request'),('Validate','Proposals'),('Search','Proposals'),('Motion','Local')]:attrs.append('constraint=false')
    lines.append(f'{a} -> {b}'+(' ['+', '.join(attrs)+']' if attrs else '')+';')
lines.append('}')
(root/'docs/architecture.dot').write_text('\n'.join(lines)+'\n')
out=root/'results/architecture-diagram'
out.mkdir(parents=True,exist_ok=True)
backup=out/'archive'/datetime.now().strftime('%Y%m%d-%H%M%S')
backup.mkdir(parents=True,exist_ok=True)
for filename in [*(f'architecture.{suffix}' for suffix in ('dot','mmd','pdf','svg','png')), 'generation.json','generate.py']:
    old=out/filename
    if old.exists() and not (backup/old.name).exists():shutil.copy2(old,backup/old.name)
(out/'generate.py').write_text('"""Compatibility entry point; tracked renderer is authoritative."""\nfrom pathlib import Path\nimport runpy\nrunpy.run_path(str(Path(__file__).resolve().parents[2]/"scripts/render_architecture.py"), run_name="__main__")\n')
shutil.copy2(root/'docs/architecture.dot',out/'architecture.dot')
(out/'architecture.mmd').write_text(mermaid+'\n')
for fmt in ('pdf','svg','png'):
    subprocess.run(['dot','-T'+fmt,str(root/'docs/architecture.dot'),'-o',str(out/f'architecture.{fmt}')],check=True)
record=dict(scope='architecture illustration only; not trajectory validation',nodes=len(nodes),edges=len(edges),
 sources={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (doc,root/'docs/architecture.dot',Path(__file__).resolve())})
(out/'generation.json').write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps(record,indent=2))
