import os
import re
import SCons
from SCons.Action import Action
from SCons.Scanner import Scanner
import numpy as np

pyx_from_import_re = re.compile(r'^from\s+(\S+)\s+cimport', re.M)
pyx_import_re = re.compile(r'^cimport\s+(\S+)', re.M)
cdef_import_re = re.compile(r'^cdef extern from\s+.(\S+).:', re.M)

np_version = SCons.Script.Value(np.__version__)

def pyx_scan(node, env, path, arg=None):
  contents = node.get_text_contents()
  env.Depends(str(node).split('.')[0] + env['CYTHONCFILESUFFIX'], np_version)

  # from <module> cimport ...
  matches = pyx_from_import_re.findall(contents)
  # cimport <module>
  matches += pyx_import_re.findall(contents)

  # Modules can be either .pxd or .pyx files
  files = [m.replace('.', '/') + '.pxd' for m in matches]
  files += [m.replace('.', '/') + '.pyx' for m in matches]

  # cdef extern from <file>
  files += cdef_import_re.findall(contents)

  # Handle relative imports
  cur_dir = str(node.get_dir())
  files = [cur_dir + f if f.startswith('/') else f for f in files]

  # Filter out non-existing files (probably system imports)
  files = [f for f in files if env.File(f).exists()]
  return env.File(files)


pyxscanner = Scanner(function=pyx_scan, skeys=['.pyx', '.pxd'], recursive=True)
cythonAction = Action("$CYTHONCOM")

# Cython 生成代码头部会写入源码的绝对路径（Compiler/Main.py 里做了 abspath），
# 直接提交生成文件就会写死构建机的用户名和目录（如 <家目录>/cp-pc/...）。
# 这些生成文件是进版本库的，因此生成后统一改写成相对仓库根目录的路径，
# 保证不同机器、不同目录构建出的内容一致，不会互相覆盖出无意义的 diff。
_cython_metadata_re = re.compile(r'(/\* BEGIN: Cython Metadata)(.*?)(END: Cython Metadata \*/)', re.S)
_abs_path_re = re.compile(r'"(/[^"\n]*)"')


def relativize_cython_metadata(target, source, env):
  root = env.Dir('#').abspath
  for node in env.Flatten(target):
    path = str(node)
    if not path.endswith(('.c', '.cpp')) or not os.path.isfile(path):
      continue
    with open(path, 'rb') as f:
      text = f.read().decode('utf-8', 'surrogateescape')

    def _replace(match):
      relative = os.path.relpath(match.group(1), root).replace(os.sep, '/')
      return '"%s"' % relative

    new_text = _cython_metadata_re.sub(
      lambda m: m.group(1) + _abs_path_re.sub(_replace, m.group(2)) + m.group(3), text)
    if new_text != text:
      with open(path, 'wb') as f:
        f.write(new_text.encode('utf-8', 'surrogateescape'))


normalizeAction = Action(relativize_cython_metadata, lambda target, source, env: None)
cythonBuildAction = cythonAction + normalizeAction


def create_builder(env):
  try:
    cython = env['BUILDERS']['Cython']
  except KeyError:
    cython = SCons.Builder.Builder(
      action=cythonBuildAction,
      emitter={},
      suffix=cython_suffix_emitter,
      single_source=1
    )
    env.Append(SCANNERS=pyxscanner)
    env['BUILDERS']['Cython'] = cython
  return cython

def cython_suffix_emitter(env, source):
  return "$CYTHONCFILESUFFIX"

def generate(env):
  env["CYTHON"] = "cythonize"
  env["CYTHONCOM"] = "$CYTHON $CYTHONFLAGS $SOURCE"
  env["CYTHONCFILESUFFIX"] = ".cpp"

  c_file, _ = SCons.Tool.createCFileBuilders(env)

  c_file.suffix['.pyx'] = cython_suffix_emitter
  c_file.add_action('.pyx', cythonBuildAction)

  c_file.suffix['.py'] = cython_suffix_emitter
  c_file.add_action('.py', cythonBuildAction)

  create_builder(env)

def exists(env):
  return True
