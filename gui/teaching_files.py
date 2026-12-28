"""Source ownership for GUI teaching sessions, including imports of older files."""
from pathlib import Path
from teach_session import empty_session, read_session

SOURCES = {"simulation": "仿真", "real": "实物"}
SOURCE_DIRECTORIES = {"simulation": "sim", "real": "real"}
TEACH_ROOT = Path(__file__).resolve().parents[1] / "out" / "teach-gui"
ORIGINAL = TEACH_ROOT / "sim" / "teach-20261207-114405.json"
PREVIOUS_ORIGINAL = TEACH_ROOT.parent / ORIGINAL.name


def is_original(path):
    return path.resolve() in (ORIGINAL.resolve(), PREVIOUS_ORIGINAL.resolve())


def draft(source):
    return dict(empty_session(), record_source=source)


def source_of(entry):
    origin = entry.get("record_source")
    capture = entry.get("capture", {})
    if ("anchor_sample" in capture or capture.get("source") in ("/cspace/telemetry", "legacy_udp")
            or "pt_mask" in capture):
        if origin == "simulation":
            raise ValueError("实物采集标记与仿真来源冲突，拒绝混用")
        return "real"
    return origin


def verify_destination(root, path, source, entry, *, allow_capture_update=False):
    if source_of(entry) != source:
        raise ValueError("当前会话与录制来源不符")
    resolved = path.resolve()
    if is_original(resolved):
        raise ValueError("原 ToValve 文件受保护，请另存副本")
    folder = (root / SOURCE_DIRECTORIES[source]).resolve()
    if not resolved.is_relative_to(folder):
        raise ValueError(f"{SOURCES[source]}示教会话须保存到 {folder}")
    if path.exists():
        old = read_session(path)
        if source_of(old) != source or "record_source" not in old:
            raise ValueError("不覆盖其他来源或未标明来源的文件，请使用新文件名")
        if not allow_capture_update and old.get("capture") != entry.get("capture"):
            raise ValueError("不能用其他会话覆盖独立采集文件")


def session_path(directory, name):
    name = name.strip().removesuffix(".json").strip()
    if (not name or name in (".", "..") or "/" in name or "\\" in name
            or not name.isprintable() or len(name.encode()) > 220):
        raise ValueError("请输入有效的会话名称，不含路径")
    result = directory / (name + ".json")
    suffix = 2
    while result.exists() or result.is_symlink():
        result = directory / f"{name}-{suffix}.json"
        suffix += 1
    return result


def review_only(entry):
    meta = entry.get('capture', {})
    return bool(meta.get('breaks') or meta.get('review_only'))


def review_block_reason(entry):
    meta = entry.get('capture', {})
    if meta.get('validation_error'):
        return str(meta['validation_error'])
    if meta.get('breaks'):
        return '轨迹存在未衔接断点，请先重新平滑或修正'
    return '关节运动检测未通过，禁止直接下发'
