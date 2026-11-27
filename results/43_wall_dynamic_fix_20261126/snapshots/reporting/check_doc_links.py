from pathlib import Path
import re,urllib.parse
root=Path.cwd();errors=[];count=0
for p in [root/'README.md',*sorted((root/'docs').rglob('*.md'))]:
 text=p.read_text()
 for m in re.finditer(r'(?<!!)\[[^\]\n]+\]\(([^\n)]+)\)|!\[[^\]\n]*\]\(([^\n)]+)\)',text):
  href=(m.group(1) or m.group(2)).strip()
  if href.startswith('<'):href=href[1:href.index('>')]
  if href.startswith(('http:','https:','mailto:','codex:','#','plugin:')):continue
  path=urllib.parse.unquote(href.split('#')[0])
  if not path:continue
  # Markdown link titles are absent in the maintained docs.
  target=Path(path) if path.startswith('/') else p.parent/path
  count+=1
  if not target.exists():errors.append((str(p.relative_to(root)),path))
print('links_checked',count,'missing',len(errors))
for e in errors:print(e)
if errors:raise SystemExit(1)
