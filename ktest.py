
from datetime import datetime
from typing import Callable, List, Dict, Any, Optional
from functools import wraps
import typer
from typer.main import get_command

kaibot = typer.Typer(help="kaibot testcase center")

_KAIBOT_TESTCASE_MAP = {}

def kai_testcase(name: str, info: str):
    def decorator(func):
        decorated_func = kaibot.command(name=name)(func) 
        _KAIBOT_TESTCASE_MAP[name] = {
            'func': func,
            'info': info,
        }
        return decorated_func
    return decorator


@kaibot.callback(invoke_without_command=True)
def main_callback(ctx: typer.Context):
    if ctx.invoked_subcommand is not None:
        return

    def help():
        typer.echo("testcase list:")
        for cmd_name, meta in _KAIBOT_TESTCASE_MAP.items():
            typer.echo(f"  {cmd_name}: {meta['info']}")
        typer.echo()
    
    help()

    cli = get_command(kaibot)

    while True:
        try:
            user_input = input("please input the testcase: ").strip()
            if not user_input:
                continue
            if user_input.lower() in ["exit", "quit"]:
                break
            if user_input.lower() in ["help", "h"]:
                help()
                continue

            parts = user_input.split()
            cmd_name = parts[0]

            if cmd_name not in _KAIBOT_TESTCASE_MAP:
                typer.echo(f"unknow testcase: {cmd_name}")
                continue

            run_all_global_inits()

            try:
                cli.main(args=parts, prog_name="kaibot")
            except SystemExit as e:
                if e.code != 0:
                    typer.echo(e)

            run_all_global_exits()  

        except (KeyboardInterrupt, EOFError):
            break


def kai_continue():
    return True
    yes = input("continue y/n:")
    if yes == "y":
        return True
    return False

import re
def kai_inputs(hint):
    raw = input(f'请输入{hint}: ').strip()

    return [float(x) for x in re.split(r'[,\s，]+', raw) if x]

def kai_output():
    return "./"


_global_init_functions = {}
_global_exit_functions = {}

def kai_init(func):
    _global_init_functions[func.__name__] = func

    return func

def get_all_global_inits() -> dict[str, callable]:
    return _global_init_functions.copy() 

def run_all_global_inits() -> None:
    for func_name, func in _global_init_functions.items():
        try:
            print(f"call {func_name}")
            func()
        except Exception as e:
            print(e)

def kai_exit(func):
    _global_exit_functions[func.__name__] = func

    return func

def get_all_global_exits() -> dict[str, callable]:
    return _global_exit_functions.copy() 

def run_all_global_exits(*args, **kwargs) -> None:
    for func_name, func in _global_exit_functions.items():
        try:
            print(f"call {func_name}")
            func(*args, **kwargs) 
        except Exception as e:
            print(e)
