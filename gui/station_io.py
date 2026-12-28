"""移植工作站 Bridge.cs、Telemetry.cs 和 ElfUpload.cs 的字节协议与记录格式。"""
import csv
import hashlib
import json
from datetime import datetime,timezone
from pathlib import Path
import socket
import struct
import time
import numpy as np
from cspace_protocol import LOCAL, REMOTE
from curve_record import RECORDS_DIR

BASE = Path.home()/'.local'/'share'/'tbd6-monitor'
INITIAL = np.array([-17.2375,-13.2124,42.5999,-83.5574,34.1952,88.8212,
                    -17.2375,13.2124,-42.5999,83.5574,-34.1952,91.1788])
SCALE = 360/131072
LIMITS = np.tile([179.,152.,146.,179.,179.,179.],2)
LABELS = [f'{side}_J{j}_{unit}' for side in ('L','R') for unit in ('deg','deg_s','Nm')
          for j in range(1,7)]+[f'word_{i}' for i in range(37,57)]


def frame(code,values=()):
    if len(values)>12 or any(not -2**31<=v<2**31 for v in values):
        raise ValueError('旧协议只接受 12 个 int32')
    words=[code]+[v&0xffffffff for v in values]+[0]*(12-len(values))
    return struct.pack('<14I',*words,sum(words)&0xffffffff)


def position(q):
    if np.shape(q)!=(12,) or not np.isfinite(q).all() or np.any(abs(q)>LIMITS):
        raise ValueError('关节目标超限或无效')
    cap=np.floor(LIMITS/SCALE)
    return frame(513,np.clip(np.rint(q/SCALE),-cap,cap).astype(int).tolist())


def upload_image(path):
    """保留待确认的同一份字节，杜绝确认后替换文件。原厂 QDataStream 使用大端。"""
    path=Path(path)
    if (path.suffix.lower()!='.elf' or path.name.lower()=='tbd6_costom.elf' or
            path.is_symlink() or not path.is_file() or not 64<=path.stat().st_size<=64*1024**2):
        raise ValueError('禁用文件、链接或无效的 ELF 大小')
    data=path.read_bytes()
    if data[:6]!=b'\x7fELF\x02\x01' or struct.unpack_from('<HH',data,16)!=(2,183):
        raise ValueError('仅接受小端 AArch64 ELF64 可执行文件')
    name=path.name.encode('utf-16-be')
    if len(name)>240 or any(c in path.name for c in '\\/:\r\n'):
        raise ValueError('文件名过长或含特殊字符')
    return (struct.pack('>QQI',20+len(name)+len(data),4+len(name),len(name))+name,
            data,hashlib.sha256(data).hexdigest())


def upload(path,image,timings=None):
    header,data,digest=image
    logdir=BASE/'upload-logs'
    logdir.mkdir(parents=True,exist_ok=True)
    with (logdir/(str(time.time_ns())+'.txt')).open('x',encoding='utf8') as log:
        print(datetime.now().isoformat(),path.name,len(data),digest,file=log)
        try:
            t0=time.monotonic()
            with socket.create_connection((REMOTE,11000),5,source_address=(LOCAL,0)) as sock:
                t1=time.monotonic()
                sock.settimeout(10)
                # cspace5 每次最多 recv 1024 B 当作协议头解析，其后才从 socket 继续读文件体。
                # 头与文件体若被同一 TCP 段送达，文件体开头会被当头部丢弃（曾有 970 B 丢失）。
                # 只发 54 B 文件头并短暂等待，让对端完成首次解析。等待过长会让旧应用被
                # Step1 停掉后的反馈信号量积压超过 Q_SIZE(128)，新只读固件挂接时会拒绝启动；
                # 按现场主站约 185 次/s 的反馈定时器，50 ms 只积压约 9 个令牌。
                sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
                sock.sendall(header)
                t2=time.monotonic()
                time.sleep(0.05)
                t3=time.monotonic()
                sock.sendall(data)
                sock.shutdown(socket.SHUT_WR)
                t4=time.monotonic()
        except OSError as exc:
            print(exc,file=log)
            raise
        step_timings={
            'connect_ms':(t1-t0)*1000,
            'header_ms':(t2-t1)*1000,
            'gap_ms':(t3-t2)*1000,
            'body_ms':(t4-t3)*1000,
            'send_total_ms':(t4-t0)*1000,
            'header_bytes':len(header),
            'body_bytes':len(data),
        }
        if timings is not None:
            timings.update(step_timings)
        print(
            f"分步耗时(ms): 建连={step_timings['connect_ms']:.1f} "
            f"协议头({len(header)}B)={step_timings['header_ms']:.1f} "
            f"防粘包间隔={step_timings['gap_ms']:.1f} "
            f"文件体({len(data)}B)={step_timings['body_ms']:.1f} "
            f"总计={step_timings['send_total_ms']:.1f}",
            file=log,
        )
        print('发送完成，原厂无应用层回执',file=log)


class Capture:
    """落盘所有原始包，工作簿从已关闭的 CSV 导出，不在收包路径里生成 Excel。"""
    def __init__(self,labels):
        self.path=RECORDS_DIR/datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        self.path.mkdir(parents=True)
        self.start=time.monotonic()
        self.files=[]
        with (self.path/'column_labels.csv').open('x',encoding='utf-8-sig',newline='') as f:
            csv.writer(f).writerows(zip(LABELS,labels))
        (self.path/'column_labels.json').write_text(
            json.dumps({'version':1,'labels':list(labels)},ensure_ascii=False,indent=2)+'\n',
            encoding='utf-8')
        for name,columns in [('joint_feedback',labels[:36]),('raw_words',labels),
                             ('raw_udp',['host','check','hex'])]:
            f=(self.path/(name+'.csv')).open('x',encoding='utf-8-sig',newline='')
            self.files.append(f)
            writer=csv.writer(f)
            writer.writerow(['rx_utc','elapsed_s',*columns])
            setattr(self,name,writer)

    def write(self,data,words=None,valid=True):
        prefix=[datetime.now(timezone.utc).isoformat(),time.monotonic()-self.start]
        self.raw_udp.writerow([*prefix,REMOTE,'ok' if valid else 'invalid',data.hex()])
        if words is None:
            return
        self.raw_words.writerow([*prefix,*words])
        self.joint_feedback.writerow([*prefix,*[v*(SCALE if i%18<6 else .001)
                                               for i,v in enumerate(words[:36])]])

    def close(self):
        for fp in self.files:
            fp.close()

    def excel(self):
        from openpyxl import Workbook
        from openpyxl.styles import PatternFill
        book=Workbook()
        sheet=book.active
        sheet.title='双臂关节反馈'
        with (self.path/'joint_feedback.csv').open(encoding='utf-8-sig') as f:
            rows=csv.reader(f)
            labels=next(rows)
            sheet.append(labels)
            for i,cell in enumerate(sheet[1]):
                cell.data_type='s'
                color='E2E8F0' if i<2 else ('C7E2FD','FBD0DE','FFE5BF')[(i-2)%18//6]
                cell.fill=PatternFill('solid',fgColor=color)
            for row in rows:
                sheet.append([row[0],*map(float,row[1:])])
        sheet.freeze_panes='C2'
        sheet.auto_filter.ref=sheet.dimensions
        sheet.column_dimensions['A'].width=36
        book.save(self.path/'关节反馈.xlsx')
