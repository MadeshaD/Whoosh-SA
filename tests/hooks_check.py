"""Run MinGW x86 hooks on an in-memory US 1.0 image with stub Win32 APIs.
Usage: python hooks_check.py gta_sa.exe Whoosh.SA.asi linker.map
Requires pefile and unicorn. No game files are modified.
"""
import re
import struct
import sys
import pefile
from unicorn import Uc, UC_ARCH_X86, UC_MODE_32, UC_HOOK_CODE
from unicorn.x86_const import UC_X86_REG_EAX, UC_X86_REG_ESP, UC_X86_REG_ECX, UC_X86_REG_EIP

gta, asi, symbols = sys.argv[1:]
exe = pefile.PE(gta, fast_load=True)
dll = pefile.PE(asi)
base = dll.OPTIONAL_HEADER.ImageBase
with open(symbols, encoding='utf-8', errors='replace') as f:
    link_map = f.read()
entry = int(re.search(r'0x([0-9a-f]+)\s+DllMain@12', link_map).group(1),16)
game_image = exe.get_memory_mapped_image()
plugin_image = dll.get_memory_mapped_image()
audio, lights, scene, effects, hud, text, end = 0x53e98b,0x53e997,0x53eabf,0x53ead3,0x53eb12,0x53ebb1,0x53ebe4
ignite, loop1, loop2 = 0x4fb0cd,0x4fb1b2,0x4fb1d3
external=0x20010000
stack=0x20080000
stop=0x20000020

def test(before=(), after=(), fail=0, bad=(), version_ok=True, startup=None):
    cpu=Uc(UC_ARCH_X86, UC_MODE_32)
    write=cpu.mem_write
    def read(a):return int.from_bytes(cpu.mem_read(a,4),'little')
    def put(a,*values):write(a,struct.pack('<%dI'%len(values),*[v&0xffffffff for v in values]))
    def callsite(a):return (a+5+read(a+1))&0xffffffff
    def run(a,*args):
        put(stack,stop,*args)
        cpu.reg_write(UC_X86_REG_ESP,stack)
        cpu.reg_write(UC_X86_REG_ECX,0xb6bc90)
        try:cpu.emu_start(a,stop,count=200000)
        except Exception:
            print('from',hex(a),log,'execution at',hex(cpu.reg_read(UC_X86_REG_EIP)))
            raise
        assert cpu.reg_read(UC_X86_REG_EIP)==stop,hex(a)
        assert cpu.reg_read(UC_X86_REG_ESP)==stack+4+4*len(args)
    def replace(site):put(site+1,external-site-5)
    for pe,data in [(exe,game_image),(dll,plugin_image)]:
        b=pe.OPTIONAL_HEADER.ImageBase
        cpu.mem_map(b,(pe.OPTIONAL_HEADER.SizeOfImage+4095)&~4095)
        write(b,data)
    cpu.mem_map(0x20000000,0x100000)
    def arg(n):return read(cpu.reg_read(UC_X86_REG_ESP)+n*4)
    log=[]
    def stub(a,n,f):
        write(a,b'\xc2'+struct.pack('<H',4*n))
        def callback(q,addr,size,d):
            value=f()
            cpu.reg_write(UC_X86_REG_EAX,(value or 0)&0xffffffff)
        cpu.hook_add(UC_HOOK_CODE,callback,begin=a,end=a)
    def query():
        a=arg(1)
        if a<0x400000 or a==0x30000000:return 0
        put(arg(2),a&~0xfff,0,0,4096,0x1000,0x20,0)
        return 28
    def protect():
        if arg(1)==fail+1 and arg(3)==0x40:return 0
        put(arg(4),0x20)
        return 1
    api={'GetModuleHandleW':(1,lambda:0x400000 if version_ok and not arg(1) else 0),
         'GetModuleHandleExW':(3,lambda:1),'VirtualQuery':(3,query),'VirtualProtect':(4,protect),
         'GetCurrentProcess':(0,lambda:-1),'FlushInstructionCache':(3,lambda:1),
         'GetModuleFileNameW':(3,lambda:log.append('init')),
         'OutputDebugStringA':(1,lambda:log.append('diagnostic')),
         'GetTickCount':(0,lambda:5000),
         'malloc':(0,lambda:0x20090000),'free':(0,lambda:0),'memset':(0,lambda:write(arg(1),bytes([arg(2)&255])*arg(3)) or arg(1)),
         'memcmp':(0,lambda:int(cpu.mem_read(arg(1),arg(3))!=cpu.mem_read(arg(2),arg(3)))),
         'memcpy':(0,lambda:write(arg(1),bytes(cpu.mem_read(arg(2),arg(3)))) or arg(1))}
    if startup:
        # Logging is the only INI override. Win32 I/O and worker creation are
        # recorded without writing to disk or starting a thread in the emulator.
        folder='D:\\GTA San Andreas\\modloader\\Whoosh.SA\\'
        def wide(p):
            return bytes(cpu.mem_read(p,512)).decode('utf-16le',errors='ignore').split('\0')[0]
        def string(p):
            return bytes(cpu.mem_read(p,256)).split(b'\0')[0].decode('ascii',errors='ignore')
        def send(p,s):
            write(p,(s+'\0').encode('utf-16le'))
            return len(s)
        heap=[0x20090000]
        def alloc():
            sz=arg(1)
            p=heap[0]
            heap[0]+=(sz+15)&~15
            assert heap[0]<0x200f0000
            return p
        held=[False]
        def profile():
            assert wide(arg(6))==folder+'Whoosh.SA.ini',wide(arg(6))
            key=wide(arg(2))
            if key=='Logging':return send(arg(4),'1')
            return send(arg(4),wide(arg(3)))
        def wcstol():
            s=wide(arg(1))
            put(arg(2),arg(1)+2*len(s))
            return int(s or '0')
        def wfopen():
            path=wide(arg(1))
            assert path==folder+'Whoosh.SA.log',path
            log.append(wide(arg(2)))
            return 0x20070000
        def fprintf():
            fmt=string(arg(2))
            if fmt.startswith('FrameSource='):
                log.append((string(arg(3)),arg(4),arg(5),hex(arg(6)),hex(arg(7)),arg(8),arg(9)))
            if fmt.startswith('Whoosh.SA '):log.append('settings')
            return 1
        api.update({'GetModuleFileNameW':(3,lambda:send(arg(2),folder+'Whoosh.SA.asi')),
                    'GetPrivateProfileStringW':(6,profile),'wcslen':(0,lambda:len(wide(arg(1)))),
                    'wcstol':(0,wcstol),'malloc':(0,alloc),
                    'memmove':api['memcpy'],'_wfopen':(0,wfopen),'fclose':(0,lambda:0),
                    'WaitForSingleObject':(2,lambda:258),
                    'GetAsyncKeyState':(1,lambda:0x8000 if held[0] and arg(1)==120 else 0),'GetForegroundWindow':(0,lambda:11),
                    'GetWindowThreadProcessId':(2,lambda:put(arg(2),101) or 1),'GetCurrentProcessId':(0,lambda:101),
                    'CreateEventW':(4,lambda:1),'CreateThread':(6,lambda:log.append('worker') or 1)})
        for a,name in re.findall(r'0x([0-9a-f]{8})\s+(fprintf\b[^\n]*|__mingw_wcstof)\n',link_map):
            a=int(a,16)
            if name.startswith('fprintf'):stub(a,0,fprintf)
            else:
                stub(a,0,lambda:put(arg(2),arg(1)+2))
                write(a,b'\xd9\xe8\xc3')  # fld1 / ret for Logging=1
    addr=0x20001000
    for lib in dll.DIRECTORY_ENTRY_IMPORT:
        for item in lib.imports:
            name=item.name.decode()
            if name in api:
                put(item.address,addr)
                stub(addr,*api[name])
                addr+=16
    for site in [audio,scene,effects,hud,text,end,0x53eba2]:
        stub(callsite(site),0,lambda site=site:log.append(site))
    stub(external,0,lambda:log.append('external'))
    for site in before:replace(site)
    for site in bad:write(site,b'\x90'*5)
    put(0xba67a4,1)
    put(0xb7cb4c,42)
    original={s:callsite(s) for s in [lights,audio,scene,effects,hud,text,ignite,loop1,loop2]}
    run(entry,base,1,0)
    if not version_ok:
        assert all(callsite(s)==v for s,v in original.items())
        return
    assert callsite(lights)==original[lights]
    if audio in before:assert callsite(audio)==external
    if fail or any(s in before for s in (ignite,loop1,loop2)):
        assert all(callsite(s)==original[s] for s in (ignite,loop1,loop2))
    else:assert all(callsite(s)>=base for s in (ignite,loop1,loop2))
    for site in bad:assert bytes(cpu.mem_read(site,5))==b'\x90'*5
    for site in after:replace(site)
    if startup:
        # F9 stays pressed for two frames. Expect only one reload and no
        # second worker or truncation of the log during that reload.
        for frame in range(42,47):
            held[0]=frame in (43,44)
            put(0xb7cb4c,frame)
            for site in (audio,scene,effects,hud,text,end):
                if site not in bad:run(callsite(site))
        status=[v for v in log if isinstance(v,tuple)]
        assert len(status)==2 and all(v[0]==startup for v in status),log
        if not bad:assert status[0][3:]==('0xf','0x1fff',1,1),status
        assert log.count('wb')==1 and log.count('settings')==2 and log.count('worker')==1,log
        return
    for frame in [42,43,0xffffffff,0]:
        put(0xb7cb4c,frame)
        log.clear()
        for site in (audio,scene,effects,hud,text,end):
            if site not in bad:run(callsite(site))
        assert log.count('init')==1,log
        for site in (audio,scene,effects,hud,text,end):
            if site not in before+after+bad:assert log.count(site)==1,(hex(site),log)
        assert log.count('external')==sum(s in before+after for s in (audio,scene,effects,hud,text,end)),log
    log.clear()
    put(0xb7cb4c,1)
    for site in (audio,text,end):
        if site not in bad:run(callsite(site))
    assert log.count('init')==1,log

test()
test(before=(lights,))
test(before=(audio,lights))
test(after=(audio,lights))
test(before=(audio,lights,scene,hud,effects))
test(bad=(0x52c90b,lights,audio))
test(before=(audio,),bad=(0x52c90b,))
test(before=(loop2,))
test(fail=loop2)
test(bad=(effects,0x52c971))
test(bad=(audio,scene,hud,effects))
test(after=(scene,effects,hud,audio))
test(after=(audio,scene,effects,hud,text,lights))
test(before=(end,audio,lights))
test(fail=loop1)
test(version_ok=False)
test(startup='audio')
test(before=(audio,lights),startup='scene')
test(after=(audio,scene,effects,hud),startup='fonts')
test(bad=(audio,scene,effects,hud,text),startup='end')
print('Frame callbacks, menu, rollover, foreign calls, invalid sites, rollback, logging and F9 passed')
