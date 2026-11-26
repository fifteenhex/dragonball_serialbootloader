project('musashi', 'c', license : 'MIT')

# Only the disassembler. It reads memory through the host's
# m68k_read_disassembler_8/16/32().
musashi_lib = static_library('musashi', 'm68kdasm.c',
  c_args : ['-w'])

musashi_dep = declare_dependency(link_with : musashi_lib,
  include_directories : include_directories('.'))
