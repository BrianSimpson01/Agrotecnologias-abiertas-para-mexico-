#!/usr/bin/env python3
"""Restaura un respaldo ROS verificado; conserva también el paquete reemplazado."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('respaldo',type=Path)
    parser.add_argument('--workspace',type=Path,default=Path('/ws'))
    args=parser.parse_args()
    if args.respaldo.is_symlink():raise SystemExit('El respaldo es un enlace; revisar manualmente.')
    source=args.respaldo.resolve();workspace=args.workspace.resolve()
    target=workspace/'tractor_rtk_volante_prueba'
    if not workspace.is_dir() or not source.is_dir() or source==target or target in source.parents:
        raise SystemExit('Respaldo o workspace incorrecto.')
    if target.is_symlink():raise SystemExit('El destino es un enlace; revisar manualmente.')
    for proc in Path('/proc').glob('[0-9]*/cmdline'):
        try:argv=proc.read_bytes().split(b'\0')
        except OSError:continue
        if any(os.path.basename(a)==b'rtk_volante_prueba.py' for a in argv):
            raise SystemExit('NAVEGACION ACTIVA: detener el tractor y cerrar el nodo antes de restaurar.')
    subprocess.run([sys.executable,str(source/'verificar_version.py')],check=True)
    staging=Path(tempfile.mkdtemp(prefix='preparacion_restaurar_',dir=workspace))
    preserved=None
    try:
        incoming=staging/target.name
        shutil.copytree(source,incoming,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
        if target.exists():
            preserved=Path(tempfile.mkdtemp(prefix='respaldo_antes_restaurar_',dir=workspace))
            target.rename(preserved/target.name)
        try:incoming.rename(target)
        except BaseException:
            if preserved is not None:(preserved/target.name).rename(target)
            raise
    finally:shutil.rmtree(staging,ignore_errors=True)
    print('RESTAURADO:',target)
    if preserved is not None:print('PAQUETE REEMPLAZADO CONSERVADO:',preserved/target.name)
    print('No se inicio navegacion ni se cambiaron firmware o parametros RTK.')


if __name__=='__main__':main()
