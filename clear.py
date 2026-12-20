import re
from pathlib import Path

src = Path("/home/thaonhi/Downloads/Bao_cao_PBL6_DynamuhSim_7_chuong.md")
text = src.read_text(encoding="utf-8")
clean = re.sub(r'!\[[^\]]*\]\(data:image/[^)]+\)', '[HÌNH ẢNH]', text)
out = src.with_name("Bao_cao_PBL6_clean.md")
out.write_text(clean, encoding="utf-8")
print(f"Xong: {out.name} ({len(clean):,} ký tự)")