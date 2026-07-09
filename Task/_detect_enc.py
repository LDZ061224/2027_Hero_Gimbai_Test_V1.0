import sys, io

path = r"D:\RM_WorkSpace\2026_Hero\2026RM_Hero (2)\2024_Hero_Gimbal.6.5\Task\Launch.c"
raw = open(path, "rb").read()

def can(enc):
    try:
        raw.decode(enc); return True
    except Exception as e:
        return str(e)

print("python:", sys.version.split()[0])
print("bytes :", len(raw))
print("crlf  :", raw.count(b"\r\n"), " lone_lf:", raw.count(b"\n") - raw.count(b"\r\n"))
print("gbk       :", can("gbk"))
print("gb18030   :", can("gb18030"))
print("utf-8     :", can("utf-8"))

txt = raw.decode("gb18030")
sig = txt.find("void Launch_TestCtrl(void)")
end = txt.find("}/* Launch_TestCtrl() */")
print("sig_idx   :", sig)
print("end_idx   :", end)
print("span_chars:", (end + len("}/* Launch_TestCtrl() */")) - sig if sig >= 0 and end >= 0 else "NOT FOUND")
# show a known chinese line decoded, as unicode escapes (console-safe)
i = txt.find("Push_PositionZero")
print("sample_uni:", txt[i-40:i].encode("unicode_escape").decode())
