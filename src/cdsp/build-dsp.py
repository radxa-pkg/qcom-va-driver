#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Invoke the independent Hexagon compiler from a native Linux Meson build."""
import argparse
from pathlib import Path
import re
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument('arch', choices=('v68', 'v69', 'v73', 'v75', 'v79', 'v81'))
parser.add_argument('--cc', type=Path, required=True)
parser.add_argument('--target', required=True)
parser.add_argument('--cstdlib', default='')
parser.add_argument('--compile-flags', default='')
parser.add_argument('--link-flags', default='')
parser.add_argument('--include-dir', type=Path, required=True)
parser.add_argument('--lib-dir', type=Path, required=True)
parser.add_argument('--rpc-include-dir', type=Path, required=True)
parser.add_argument('--generated-dir', type=Path, required=True)
parser.add_argument('--source-dir', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()

arch = args.arch
cc = args.cc
target = args.target
extra_compile_flags = [flag for flag in args.compile_flags.split(';') if flag]
extra_link_flags = [flag for flag in args.link_flags.split(';') if flag]
include_dir = args.include_dir
lib_dir = args.lib_dir
rpc_include_dir = args.rpc_include_dir
generated = args.generated_dir
source = args.source_dir
output = args.output
cstdlib_flags = ['--cstdlib=' + args.cstdlib] if args.cstdlib else []
resource = subprocess.check_output([str(cc), '--no-default-config', '-print-resource-dir'], text=True).strip()
flags = ['--no-default-config', '--target=' + target, '-m' + arch, '-mhvx=' + arch,
         '-mhvx-length=128B', '-O3', '-fshort-enums', '-G0', '-fPIC', '-fno-stack-protector',
         '-Wall', '-Werror', '-nostdinc', '-isystem', resource + '/include', '-isystem', str(include_dir),
         '-I' + str(rpc_include_dir), '-I' + str(generated), '-I' + str(source)] + cstdlib_flags + extra_compile_flags
objects = []
object_dir = output.parent / arch
object_dir.mkdir(exist_ok=True)
# QAIC embeds its default module filename in an exported URI. Keep that
# metadata consistent with this variant, including the string's array size.
skel = object_dir / 'iris_vpp_skel.c'
skel_text, count = re.subn(r'(char iris_vpp_skel_handle_invoke_uri)\[[^\]]*\]',
                         r'\1[]', (generated / skel.name).read_text())
if count != 1 or skel_text.count('libiris_vpp_skel.so') != 1:
    raise SystemExit('Unexpected QAIC skeleton URI declaration')
skel.write_text(skel_text.replace('libiris_vpp_skel.so', output.name))
for src in [skel, source / 'dsp.c']:
    obj = object_dir / (src.stem + '.o')
    subprocess.run([str(cc), *flags, '-c', str(src), '-o', str(obj)], check=True)
    objects.append(str(obj))
subprocess.run([str(cc), '--no-default-config', '--target=' + target, *cstdlib_flags, '-m' + arch,
                '-shared', '-G0', '-L' + str(lib_dir), '-Wl,-Bsymbolic',
                '-Wl,-soname,' + output.name,
                *['-Wl,--wrap=' + name for name in ['malloc', 'calloc', 'free', 'realloc', 'memalign']],
                *objects, *extra_link_flags, '-o', str(output)], check=True)
