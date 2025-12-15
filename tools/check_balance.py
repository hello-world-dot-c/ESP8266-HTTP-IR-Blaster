import sys
p='e:/ESA_new/___Private___/ESP8266-HTTP-IR-Blaster/src/IRController.ino'
with open(p,'r',encoding='utf-8') as f:
    s=f.read()
stack=[]
line=1;col=0
pairs={')':'(',']':'[','}':'('} # note braces for braces only
for i,ch in enumerate(s):
    if ch=='\n':
        line+=1;col=0;continue
    col+=1
    if ch in '({[':
        stack.append((ch,line,col))
    elif ch in ')}]':
        if not stack:
            print('Unmatched closing',ch,'at',line,col);sys.exit(2)
        top,tl,tc=stack.pop()
        if (top=='(' and ch!=')') or (top=='[' and ch!=']') or (top=='{' and ch!='}'):
            print('Mismatched',top,'vs',ch,'at',line,col);sys.exit(3)
if stack:
    print('Unclosed at end:',stack[-1]);sys.exit(4)
print('All balanced')
