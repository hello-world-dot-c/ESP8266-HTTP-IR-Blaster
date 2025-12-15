p='e:/ESA_new/___Private___/ESP8266-HTTP-IR-Blaster/src/IRController.ino'
with open(p,'r',encoding='utf-8') as f:
    lines=f.readlines()
stack=[]
for lineno,ln in enumerate(lines, start=1):
    i=0
    in_single=False
    in_double=False
    while i < len(ln):
        ch=ln[i]
        if ch=='\\':
            i+=2; continue
        if in_single:
            if ch=="'": in_single=False
            i+=1; continue
        if in_double:
            if ch=='"': in_double=False
            i+=1; continue
        if ch=="'": in_single=True; i+=1; continue
        if ch=='"': in_double=True; i+=1; continue
        if ch in '({[':
            stack.append((ch,lineno,i+1,ln.strip()))
        elif ch in ')}]':
            if not stack:
                print('Unmatched closing',ch,'at',lineno,i+1)
                break
            top,tl,tc,context = stack.pop()
            match = (top=='(' and ch==')') or (top=='[' and ch==']') or (top=='{' and ch=='}')
            if not match:
                print('Mismatch at',lineno,i+1,'closing',ch,'but top was',top,'from',tl,tc)
                print('Top context:',context)
                print('Current line:',ln.strip())
                break
        i+=1
else:
    if stack:
        print('Remaining stack size',len(stack))
        for item in stack[-10:]:
            print(item)
    else:
        print('All balanced')
