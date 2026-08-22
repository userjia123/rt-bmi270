from building import *

cwd     = GetCurrentDir()
src     = Glob('src/bmi270.c')
inc     = [cwd + '/inc']

if GetDepend('BMI270_USING_SENSOR_FRAMEWORK'):
    src += ['src/bmi270_sensor.c']
    inc += [cwd + '/src']

if GetDepend('BMI270_USING_SAMPLE'):
    src += ['examples/bmi270_sample.c']

group = DefineGroup('bmi270', src, depend = ['PKG_USING_BMI270'], CPPPATH = inc)

Return('group')
