"""Small scriptable entry point; commissioning stays inside the same SDK."""
import argparse
import json
import time
from pathlib import Path
from . import Config, SwerveSystem, SDKError
from .export import export_bundle


def main(argv=None):
    parser=argparse.ArgumentParser(prog='rone')
    sub=parser.add_subparsers(dest='action',required=True)
    p=sub.add_parser('init'); p.add_argument('path'); p.add_argument('--module',action='store_true')
    p=sub.add_parser('validate'); p.add_argument('config')
    p=sub.add_parser('export'); p.add_argument('config'); p.add_argument('directory')
    p=sub.add_parser('discover'); p.add_argument('config')
    p=sub.add_parser('simulate'); p.add_argument('--config'); p.add_argument('--seconds',type=float,default=2.)
    p=sub.add_parser('commission'); p.add_argument('config'); p.add_argument('module'); p.add_argument('operation')
    p.add_argument('--params',default='{}',help='JSON object with operation parameters')
    args=parser.parse_args(argv)
    try:
        if args.action=='init':
            (Config.default_module() if args.module else Config.default_vehicle()).save(args.path)
            print(args.path); return 0
        config=Config.load(args.config) if args.config else Config.default_vehicle()
        if args.action=='validate': config.validate(); print('Configuration valid'); return 0
        if args.action=='export': print(json.dumps(export_bundle(config,args.directory),indent=2)); return 0
        if args.action=='simulate': config.data['can']['backend']='simulator'
        with SwerveSystem(config) as system:
            if args.action=='commission':
                result=system.commission(args.operation,args.module,**json.loads(args.params))
                config.save(args.config)
            elif args.action=='simulate':
                system.start(); deadline=time.monotonic()+args.seconds
                while time.monotonic()<deadline:
                    system.command(.15,0.,.1); system.tick(); time.sleep(.02)
                result=system.snapshot(); system.stop()
            else: result=system.discover()
            print(json.dumps(result,indent=2,allow_nan=False))
        return 0
    except (SDKError,OSError,ValueError) as exc:
        parser.exit(1,f'{exc}\n'+(json.dumps(exc.details,indent=2)+'\n' if isinstance(exc,SDKError) and exc.details else ''))


if __name__=='__main__': main()
