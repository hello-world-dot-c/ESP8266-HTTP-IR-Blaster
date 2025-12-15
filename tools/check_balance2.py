p='e:/ESA_new/___Private___/ESP8266-HTTP-IR-Blaster/src/IRController.ino'
with open(p,'r',encoding='utf-8') as f:
    lines=f.readlines()
stack=[]
for lineno,ln in enumerate(lines, start=1):
    for col,ch in enumerate(ln, start=1):
        if ch in '({[':
            stack.append((ch,lineno,col,ln.strip()))
        elif ch in ')}]':
            if not stack:
                print('Unmatched closing',ch,'at',lineno,col)
                raise SystemExit
            top,tl,tc,context = stack.pop()
            match = (top=='(' and ch==')') or (top=='[' and ch==']') or (top=='{' and ch=='}')
            if not match:
                print('Mismatch at',lineno,col,'closing',ch,'but top was',top,'from',tl,tc)
                print('Top context:',context)
                print('Current line:',ln.strip())
                raise SystemExit
print('Stack after scan size',len(stack))
if stack:
    print('Remaining top:',stack[-1])
else:
    print('All balanced')
