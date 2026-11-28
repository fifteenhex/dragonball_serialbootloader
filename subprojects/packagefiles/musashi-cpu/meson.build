project('musashi-cpu', 'c', license : 'MIT')

# The CPU core, for running 68000 code in tests. Its opcode tables are
# generated from m68k_in.c by m68kmake.
m68kmake = executable('m68kmake', 'm68kmake.c', native : true,
  c_args : ['-w'])
m68kops = custom_target('m68kops',
  input : 'm68k_in.c',
  output : ['m68kops.c', 'm68kops.h'],
  command : [m68kmake, '@OUTDIR@', '@INPUT@'])

musashi_cpu_lib = static_library('musashi_cpu',
  'm68kcpu.c', 'softfloat/softfloat.c', m68kops,
  c_args : ['-w'])

musashi_cpu_dep = declare_dependency(link_with : musashi_cpu_lib,
  sources : m68kops[1],
  include_directories : include_directories('.'),
  dependencies : meson.get_compiler('c').find_library('m', required : false))
