import re
from pathlib import Path

p = Path('builder/patch_pon.py')
s = p.read_text(encoding='utf-8')
bs_t = chr(92) + 't'
s = re.sub(r"r'''(.*?)'''", lambda m: "r'''" + m.group(1).replace(bs_t, chr(9)) + "'''", s, flags=re.S)
p.write_text(s, encoding='utf-8', newline='\n')
