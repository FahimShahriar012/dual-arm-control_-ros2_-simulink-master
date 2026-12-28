"""CSPACE 直连表格的 JSON 分组格式化配置与 JSON 列名标签读写。"""
import json
from pathlib import Path
from station_io import LABELS

DEFAULT_SAMPLE_FORMAT = Path(__file__).resolve().parent / 'examples' / 'sample.json'
DEFAULT_LABELS_PATH = Path(__file__).resolve().parent / 'examples' / 'labels_default.json'


def validate_labels(names):
    if not isinstance(names, list) or len(names) != len(LABELS):
        raise ValueError(f'列名标签需要 {len(LABELS)} 项非空纯文本名称')
    cleaned = []
    for item in names:
        if not isinstance(item, str) or not item.strip() or item.lstrip()[0] in '=+-@':
            raise ValueError('列名标签存在空项或非法前缀（= + - @）')
        cleaned.append(item.strip())
    return cleaned


def dump_labels_json(labels):
    cleaned = validate_labels(list(labels))
    return json.dumps({'version': 1, 'labels': cleaned}, ensure_ascii=False, indent=2) + '\n'


def load_labels_json(text):
    data = json.loads(text)
    if isinstance(data, list):
        names = data
    elif isinstance(data, dict) and isinstance(data.get('labels'), list):
        names = data['labels']
    else:
        raise ValueError('JSON 列名文件须为字符串数组或包含 "labels" 数组的对象')
    return validate_labels(names)


def resolve_field(spec, current_labels):
    if isinstance(spec, bool):
        raise ValueError(f'无效字段引用：{spec!r}')
    if isinstance(spec, int):
        if 1 <= spec <= len(LABELS):
            return spec - 1
        raise ValueError(f'字段序号超出 1..{len(LABELS)}：{spec}')
    if isinstance(spec, str):
        key = spec.strip()
        if key in LABELS:
            return LABELS.index(key)
        if key in current_labels:
            return current_labels.index(key)
        if key.isdigit():
            num = int(key)
            if 1 <= num <= len(LABELS):
                return num - 1
    raise ValueError(f'无法识别的字段：{spec!r}')


def load_format_config(path_or_dict, current_labels=None):
    labels = list(current_labels) if current_labels is not None else list(LABELS)
    if isinstance(path_or_dict, (str, Path)):
        raw = json.loads(Path(path_or_dict).read_text(encoding='utf-8'))
    elif isinstance(path_or_dict, dict):
        raw = path_or_dict
    else:
        raise ValueError('格式配置必须是 JSON 文件路径或字典')
    if not isinstance(raw, dict) or not isinstance(raw.get('groups'), list) or not raw['groups']:
        raise ValueError('格式 JSON 必须包含非空 "groups" 数组')
    pairs = int(raw.get('pairs_per_row', 4))
    if not 1 <= pairs <= 6:
        raise ValueError('pairs_per_row 必须在 1..6 之间')
    groups = []
    for g in raw['groups']:
        if not isinstance(g, dict) or not isinstance(g.get('fields'), list) or not g['fields']:
            raise ValueError('每个分组必须包含非空 "fields" 数组')
        title = str(g.get('title', '未命名分组')).strip() or '未命名分组'
        indices = [resolve_field(spec, labels) for spec in g['fields']]
        groups.append({'title': title, 'indices': indices})
    return {
        'name': str(raw.get('name', '自定义格式')).strip() or '自定义格式',
        'pairs_per_row': pairs,
        'groups': groups,
    }


def build_formatted_rows(fmt, current_labels):
    """生成表格渲染行：('group', title) 或 ('fields', [(idx, label), ...])。"""
    pairs = fmt['pairs_per_row']
    rows = []
    for group in fmt['groups']:
        rows.append(('group', group['title']))
        items = [(idx, current_labels[idx]) for idx in group['indices']]
        for i in range(0, len(items), pairs):
            rows.append(('fields', items[i:i + pairs]))
    return rows
