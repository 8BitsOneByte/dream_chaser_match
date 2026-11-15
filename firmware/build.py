"""GCC build of the supplied Keil sources with heartbeat-only control changes."""
from pathlib import Path
import os,subprocess,xml.etree.ElementTree as ET
here=Path(__file__).resolve().parent
repo=here.parent
base=here
choices=list((Path.home()/'st').glob('stm32cubeide_*/plugins/*gnu-tools*/tools/bin/arm-none-eabi-gcc'))
gcc=Path(os.environ.get('ARM_GCC',str(choices[0]) if choices else 'arm-none-eabi-gcc'))
flags=['-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-Og','-g3','-ffunction-sections','-fdata-sections','-Wall','-Wextra','-DSTM32F407xx','-DUSE_HAL_DRIVER']
for inc in [here/'Core/Inc',base/'Drivers/STM32F4xx_HAL_Driver/Inc',base/'Drivers/STM32F4xx_HAL_Driver/Inc/Legacy',base/'Drivers/CMSIS/Device/ST/STM32F4xx/Include',base/'Drivers/CMSIS/Include']:
 flags+=['-I',str(inc)]
xml=ET.parse(base/'sources.uvprojx')
sources=list((here/'Core/Src').glob('*.c'))+[here/'startup_stm32f407vetx.s']
for entry in xml.findall('.//FilePath'):
 path=(base/'MDK-ARM'/entry.text.replace('\\','/')).resolve()
 if '/Drivers/' in str(path) and path.suffix=='.c':sources.append(path)
build=here/'build';build.mkdir(exist_ok=True);objects=[]
for i,src in enumerate(sources):
 obj=build/(str(i)+'_'+src.stem+'.o');objects.append(str(obj))
 subprocess.run([str(gcc),*flags,'-c',str(src),'-o',str(obj)],check=True)
elf=build/'dream_chaser_heartbeat.elf'
subprocess.run([str(gcc),*flags,*objects,'-T',str(here/'STM32F407VETX_FLASH.ld'),'--specs=nano.specs','--specs=nosys.specs','-Wl,--gc-sections','-Wl,-Map='+str(build/'firmware.map'),'-Wl,--start-group','-lc','-lm','-Wl,--end-group','-o',str(elf)],check=True)
subprocess.run([str(gcc.parent/'arm-none-eabi-size'),str(elf)],check=True)
for fmt,suffix in [('ihex','hex'),('binary','bin')]:
 subprocess.run([str(gcc.parent/'arm-none-eabi-objcopy'),'-O',fmt,str(elf),str(elf.with_suffix('.'+suffix))],check=True)
print(elf)
