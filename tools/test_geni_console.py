"""Actual target C slices and driver TX with MOCKED MMIO, not hardware proof."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'xnu-src/xnu-8796.121.2'
DRIVER = ROOT / 'xnu/files/osfmk/arm64'


def function(text, name):
    m = re.search(r'\n' + name + r'\([^;]*?\)\s*\{', text)
    assert m, name
    end, depth = text.index('{', m.start()) + 1, 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[m.start() + 1:end] + '\n'


def run(args, cwd):
    print(subprocess.list2cmdline(list(map(str, args))), flush=True)
    p = subprocess.run(args, cwd=cwd, capture_output=True, text=True)
    print(p.stdout + p.stderr, end='', flush=True)
    assert p.returncode == 0, p.returncode


def main():
    cc = os.environ.get('CC') or shutil.which('clang') or shutil.which('gcc') or shutil.which('cl')
    if not cc:
        raise SystemExit('BLOCKED: no C compiler; set CC. Target build is separate.')
    with tempfile.TemporaryDirectory(prefix='geni-console-') as directory:
        t = Path(directory)
        paths = ['pexpert/arm/pe_serial.c', 'pexpert/pexpert/arm/protos.h']
        for path in paths:
            (t / path).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(SRC / path, t / path)
        for check in (['--check'], []):
            run(['git', 'apply', *check, *['--include=' + x for x in paths], ROOT / 'xnu/hakios.patch'], t)
        serial = (t / paths[0]).read_text()
        kp = (SRC / 'pexpert/arm/pe_kprintf.c').read_text()
        assert 'STARTUP(KPRINTF, STARTUP_RANK_FIRST, PE_init_kprintf)' in kp
        assert '+osfmk/arm64/geni_uart.c\toptional nos_arm_asm' in (ROOT / 'xnu/hakios.patch').read_text()
        driver = (DRIVER / 'geni_uart.c').read_text()
        assert '__attribute__((weak))' not in driver
        # Only the MMIO accessors are substituted; production TX logic is compiled.
        driver = driver.replace(function(driver, 'geni_read32'), 'geni_read32(uintptr_t o) { return mock_read(o); }\n')
        driver = driver.replace(function(driver, 'geni_write32'), 'geni_write32(uintptr_t o, uint32_t v) { mock_write(o, v); }\n')
        shutil.copyfile(DRIVER / 'geni_uart.h', t / 'geni_uart.h')
        # Host-only freestanding types permit cl.exe without an SDK or CRT.
        (t / 'stdint.h').write_text('typedef unsigned char uint8_t; typedef unsigned int uint32_t; typedef unsigned long long uintptr_t;\n#define UINTPTR_MAX (~(uintptr_t)0)\n')
        (t / 'stdbool.h').write_text('#define bool _Bool\n#define true 1\n#define false 0\n')
        proto = (t / paths[1]).read_text()
        enum = re.search(r'typedef enum serial_device \{.*?\} serial_device_t;', proto, re.S).group()
        body = r'''
#include "geni_uart.h"
#include <stdint.h>
#define NULL ((void *)0)
#define __unused
#define HIBERNATION 0
#define kSuccess 0
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
typedef uintptr_t vm_offset_t;
typedef void *DTEntry;
static unsigned int boot=1, present=1, prop_bytes=16, maps, writes, count;
static uintptr_t reg[2]={0x98c000,0x4000};
static unsigned int protocol=2, clock_on=1, dma, stuck;
static unsigned char output[8];
static uint32_t mock_read(uintptr_t o) {
    if(o==0x68) return protocol<<8;
    if(o==0x48) return clock_on;
    if(o==0x258) return dma;
    if(o==0x40) return stuck;
    if(o==0x610) return (1u<<30)|1;
    return 0;
}
static void mock_write(uintptr_t o,uint32_t v) { writes++; if(o==0x700 && count<8) output[count++]=(unsigned char)v; }
static int PE_parse_boot_argn(const char*n,void*v,unsigned int z) { (void)n;(void)z;*(uint32_t*)v=boot;return 1; }
static int SecureDTFindEntry(const char*a,const char*b,DTEntry*e) { (void)a;(void)b;*e=reg;return present?0:-1; }
static int SecureDTGetProperty(DTEntry e,const char*n,const void**v,uint32_t*z) { (void)e;(void)n;*v=reg;*z=prop_bytes;return 0; }
static uintptr_t ml_io_map(uintptr_t a,uintptr_t z) { (void)a;(void)z;maps++;return 0x1000; }
static uintptr_t pe_arm_get_soc_base_phys(void) { return 0; }
'''
        body += driver.replace('#include "geni_uart.h"', '')
        body += enum + '\n'
        body += serial[serial.index('struct pe_serial_functions {'):serial.index('MARK_AS_HIBERNATE_DATA_CONST_LATE static struct pe_serial_functions* gPESF')].replace('#include <arm64/geni_uart.h>', '')
        body += r'''
static struct pe_serial_functions *gPESF;
static bool uart_initted,uart_hibernation,disable_uart_irq;
static bool serial_do_transmit=true;
static uint32_t serial_irq_status;
static void serial_poll(void) {}
static bool irq_available_and_ready(struct pe_serial_functions*f) { (void)f;return false; }
static void serial_wait_for_interrupt(struct pe_serial_functions*f) { (void)f; }
'''
        for name, result in [('register_serial_functions','static void'),('serial_init','int'),('uart_putc_options_','static void'),('uart_putc_options','void'),('uart_putc','void')]:
            body += result+'\n'+function(serial,name)
        body += 'static void loader_log_putc(char c) {(void)c;}\n'
        body += 'static void\n'+function(kp,'serial_putc_crlf')
        body += 'static void console_write_unbuffered(char c) {(void)c;}\nstatic void (*PE_kputc)(char);\n'
        body += 'static void\n'+function(kp,'PE_init_kprintf')
        body += r'''
int main(void) {
#ifdef BCM2837
    boot=0; CHECK(serial_init()==0 && maps==0 && writes==0);
    boot=1; present=0; CHECK(serial_init()==0 && maps==0);
    present=1; prop_bytes=8; CHECK(serial_init()==0 && maps==0);
    prop_bytes=16; reg[1]=0x800; CHECK(serial_init()==0 && maps==0);
    reg[1]=0x4000; reg[0]=UINTPTR_MAX-3; CHECK(serial_init()==0 && maps==0);
    reg[0]=0x98c000; protocol=0; CHECK(serial_init()==0 && writes==0);
    protocol=2; clock_on=0; CHECK(serial_init()==0 && writes==0);
    clock_on=1; dma=1; CHECK(serial_init()==0 && writes==0);
    dma=0; PE_init_kprintf(); CHECK(PE_kputc==serial_putc_crlf);
    CHECK(gPESF==&geni_serial_functions && gPESF->next==NULL);
    CHECK(serial_init()==1 && gPESF->next==NULL);
    for(unsigned int i=0;i<256;i++) { count=0; uart_putc((char)i); CHECK(count==1 && output[0]==i); }
    count=0; uart_putc('\n'); CHECK(count==1 && output[0]=='\n');
    count=0; PE_kputc('\n'); CHECK(count==2 && output[0]=='\r' && output[1]=='\n');
    count=0; stuck=1; uart_putc('x'); CHECK(count==0 && geni_failed);
    stuck=0; uart_putc('y'); CHECK(count==0);
#else
    PE_init_kprintf(); CHECK(PE_kputc==console_write_unbuffered && maps==0 && writes==0);
#endif
    return 0;
}
'''
        (t / 'check.c').write_text(body)
        shutil.copyfile(DRIVER / 'geni_uart.c', t / 'geni_uart.c')
        if Path(cc).name.lower() == 'cl.exe':
            run([cc, '/nologo', '/TC', '/std:c11', '/W4', '/WX', '/GS-', '/I.', '/c', 'geni_uart.c'], t)
        else:
            run([cc, '-std=c11', '-Wall', '-Wextra', '-Werror', '-I.', '-c', 'geni_uart.c'], t)
        for enabled in (True,False):
            exe=t/('check%d.exe'%enabled)
            if Path(cc).name.lower()=='cl.exe':
                args=[cc,'/nologo','/TC','/std:c11','/GS-','/I.',*(['/DBCM2837'] if enabled else []),'check.c','/Fe:'+str(exe),'/link','/nodefaultlib','/entry:main','/subsystem:console']
            else:
                args=[cc,'-std=c11','-I.',*(['-DBCM2837'] if enabled else []),'check.c','-o',str(exe)]
            run(args,t)
            run([exe],t)
        print('PASS: actual-C registration/startup/dispatch, raw LF, CRLF, timeout, prerequisites and non-BCM fallback; MOCKED MMIO only')


if __name__=='__main__':
    main()
