from pathlib import Path
import sys
base=Path(sys.argv.pop(1)).resolve()
s=base.read_text(encoding='utf-8')
a=s.index('    if "lk2nd.m28=finite-wdt-shell" not in cmd:')
b=s.index('    if "panic=10" not in cmd',a)
s=s[:a]+'''    modes = [word for word in cmd.split() if word.startswith("lk2nd.m28=")]
    if modes != ["lk2nd.m28=continuous-wdt-shell"]:
        fail("G1-WDT-TOKENS", "expected a single continuous WDT selection")
    if "lk2nd.wdt_seconds=" in cmd:
        fail("G1-WDT-TOKENS", "continuous build cannot specify a deadline")
'''+s[b:]
exec(compile(s,str(base),'exec'))
