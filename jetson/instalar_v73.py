#!/usr/bin/env python3
"""Instala solo el paquete ROS y conserva el anterior en un respaldo local.

Ejecutar después de extraer este ZIP en /ws/actualizacion_v73, con navegación
cerrada y tractor detenido. No inicia nodos, no publica y no modifica firmware.
"""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace',type=Path,default=Path('/ws'))
    args=parser.parse_args()
    source=Path(__file__).resolve().parent/'tractor_rtk_volante_prueba'
    workspace=args.workspace.resolve()
    target=workspace/source.name
    if not source.is_dir() or not workspace.is_dir() or source==target:
        raise SystemExit('Origen o workspace incorrecto; extrae primero en /ws/actualizacion_v73.')
    if target.is_symlink():
        raise SystemExit('El destino es un enlace: revisar manualmente antes de instalar.')
    # No trasladar la carpeta mientras el proceso de navegación la está usando.
    for proc in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            argv=proc.read_bytes().split(b'\0')
        except OSError:
            continue
        if any(os.path.basename(a)==b'rtk_volante_prueba.py' for a in argv):
            raise SystemExit('NAVEGACION ACTIVA: cierra rtk_volante_prueba.py con Ctrl+C y repite.')
    if target.exists():
        subprocess.run([sys.executable,str(target/'verificar_version.py')],check=True)
    subprocess.run([sys.executable,str(source/'verificar_version.py')],check=True)
    staging=Path(tempfile.mkdtemp(prefix='preparacion_v73_',dir=workspace))
    backup=None
    try:
        incoming=staging/source.name
        shutil.copytree(source,incoming,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
        if target.exists():
            backup=Path(tempfile.mkdtemp(prefix='respaldo_antes_v73_',dir=workspace))
            target.rename(backup/target.name)
        try:
            incoming.rename(target)
        except BaseException:
            if backup is not None:
                (backup/target.name).rename(target)
            raise
    finally:
        shutil.rmtree(staging,ignore_errors=True)
    print('INSTALADA V7.3 en',target,flush=True)
    if backup is not None:print('RESPALDO ANTERIOR:',backup/target.name,flush=True)
    print('No se inicio navegacion ni se enviaron ordenes al volante.',flush=True)


if __name__=='__main__':main()
