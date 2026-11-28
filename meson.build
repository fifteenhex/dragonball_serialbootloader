project('dragonball_serialbootloader', 'c',
  version : '0.1',
  default_options : ['c_std=gnu99', 'warning_level=1'])

headers = include_directories('headers')

musashi_dep = dependency('musashi', fallback : ['musashi', 'musashi_dep'])

python = find_program('python3')
bin2c = files('tools/bin2c.py')

# The 68000 snippets that get loaded into the bootstrap instruction buffer
# need a cross assembler. Without one the checked in copy of the generated
# array is used.
m68k_prefix = get_option('m68k_cross_prefix')
m68k_gcc = find_program(m68k_prefix + 'gcc', required : get_option('blobs'))
m68k_objcopy = find_program(m68k_prefix + 'objcopy', required : get_option('blobs'))

blobs = {}
if m68k_gcc.found() and m68k_objcopy.found()
  foreach name : ['readbytes', 'sendbyte', 'sendbytes', 'testinstructionbuffer', 'memtest']
    obj = custom_target(name + '.o',
      input : name + '.S',
      output : name + '.o',
      command : [m68k_gcc, '-m68000', '-nostdlib',
                 '-I' + meson.current_source_dir() / 'headers',
                 '-c', '@INPUT@', '-o', '@OUTPUT@'])
    blobs += {name : custom_target(name + '.bin',
      input : obj,
      output : name + '.bin',
      command : [m68k_objcopy, '-O', 'binary', '@INPUT@', '@OUTPUT@'],
      build_by_default : true)}
  endforeach

  readbytes_c = custom_target('readbytes.c',
    input : blobs['readbytes'],
    output : 'readbytes.c',
    command : [python, bin2c, '@INPUT@', '@OUTPUT@', 'instrbuffer_readbytes',
               '--include', 'readbytes.h', '--size', '32'])

  memtest_c = custom_target('memtest.c',
    input : blobs['memtest'],
    output : 'memtest.c',
    command : [python, bin2c, '@INPUT@', '@OUTPUT@', 'memtest',
               '--include', 'memtest.h', '--size-var'])
else
  readbytes_c = files('readbytes_prebuilt.c')
  memtest_c = files('memtest_prebuilt.c')
endif

# A crumpet can stand in for the USB serial adapter and the reset button
# (-c). libcrumpet comes installed (pkg-config), or from the crumpet repo,
# a git submodule at subprojects/crumpet next to this repo wherever it is
# cloned from; subprojects/libcrumpet links to the library inside it. A
# wrap cannot do either: its url is not taken relative to this repo, and
# its directory cannot be a subdirectory. Like meson does for submodule
# subprojects, an empty one is checked out here first.
fs = import('fs')
if not get_option('crumpet').disabled() and not fs.exists('subprojects/libcrumpet/meson.build')
  git = find_program('git', required : false)
  if git.found()
    run_command(git, '-C', meson.current_source_dir(), 'submodule', 'update',
                '--init', 'subprojects/crumpet', check : false)
  endif
endif
crumpet_dep = dependency('libcrumpet', required : get_option('crumpet'),
  fallback : ['libcrumpet', 'libcrumpet_dep'],
  # linked in, so the binary runs without the subproject's build dir
  default_options : ['default_library=static'])

sources = ['bootloader.c', readbytes_c, memtest_c]
c_args = []
if crumpet_dep.found()
  sources += 'target_crumpet.c'
  c_args += '-DHAVE_LIBCRUMPET'
endif

executable('bootloader',
  sources,
  c_args : c_args,
  include_directories : [headers, include_directories('.')],
  dependencies : [musashi_dep, crumpet_dep],
  install : true)

# memtest.S run on Musashi's 68000, against good memory and broken
musashi_cpu_dep = dependency('musashi-cpu', required : get_option('memtest_sim'),
  fallback : ['musashi-cpu', 'musashi_cpu_dep'])
if musashi_cpu_dep.found()
  test('memtest', executable('memtest_sim',
      'tests/memtest_sim.c', memtest_c,
      include_directories : include_directories('.'),
      dependencies : musashi_cpu_dep,
      build_by_default : false),
    timeout : 300)
endif
