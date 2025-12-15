p='e:/ESA_new/___Private___/ESP8266-HTTP-IR-Blaster/src/IRController.ino'
start=1128; end=1313
with open(p,'r',encoding='utf-8') as f:
    lines=f.readlines()
depth=0
for lineno in range(start, end+1):
    ln=lines[lineno-1]
    i=0
    in_single=False
    in_double=False
    for ch in ln:
        if ch=='\\':
            i+=1; continue
        if in_single:
            if ch=="'": in_single=False
            continue
        if in_double:
            if ch=='"': in_double=False
            continue
        if ch=="'": in_single=True; continue
        if ch=='"': in_double=True; continue
        if ch=='{': depth+=1
        elif ch=='}': depth-=1
    print(lineno,depth,ln.rstrip())
print('Final depth',depth)
