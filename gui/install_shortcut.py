"""将当前检出目录的示教 GUI 添加到用户的应用菜单。"""
import os
from pathlib import Path


def desktop_value(value):
    return (value.replace('\\', '\\\\').replace('\n', '\\n')
            .replace('\r', '\\r').replace('\t', '\\t'))


def main():
    gui_dir = Path(__file__).resolve().parent
    script = str(gui_dir / 'run.sh').replace('%', '%%')
    # Exec 中带引号的参数先按命令行规则转义，再按桌面文件规则转义。
    quoted = ''.join('\\' + char if char in '\\"$`' else char for char in script)
    data_home = Path(os.environ.get('XDG_DATA_HOME') or Path.home() / '.local' / 'share')
    shortcut = data_home / 'applications' / 'tbd6-teach.desktop'
    shortcut.parent.mkdir(parents=True, exist_ok=True)
    shortcut.write_text(
        '[Desktop Entry]\n'
        'Type=Application\n'
        'Name=TBD6 双臂虚实迁移\n'
        'Comment=打开 Gazebo 示教与 CSPACE 直连监控\n'
        f'Exec=/usr/bin/bash "{desktop_value(quoted)}"\n'
        f'Path={desktop_value(str(gui_dir))}\n'
        'Icon=applications-engineering\n'
        'Terminal=true\n'
        'Categories=Science;Robotics;\n',
        encoding='utf-8',
    )
    print(f'已安装快捷方式 {shortcut}')


if __name__ == '__main__':
    main()
