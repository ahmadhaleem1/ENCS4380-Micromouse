#!/usr/bin/env python3
"""Team 22, Person 3: maze generation, validation, and HAL map-dump checks.
Requires only Python 3.8+. Does not alter starter-kit/HAL/solver sources.
"""
import argparse
from collections import deque
from pathlib import Path
import re
import shutil
import sys

DIRECTIONS = ((0,1),(1,0),(0,-1),(-1,0)) # N E S W
NAMES = 'NESW'
CUSTOM = 'team22_khalid_trap'


def parse_maze(file):
    lines = Path(file).read_text(encoding='utf-8-sig').splitlines()
    lines = [line.rstrip('\r') for line in lines if line.strip()]
    if not lines:
        raise ValueError(f'{file}: empty file')
    # mms numeric format, X Y N E S W
    if all(re.fullmatch(r'\s*\d+\s+\d+\s+[01]\s+[01]\s+[01]\s+[01]\s*', line) for line in lines):
        records = [list(map(int,line.split())) for line in lines]
        w = max(r[0] for r in records) + 1
        h = max(r[1] for r in records) + 1
        data = {(x,y): tuple(bits) for x,y,*bits in records}
        if len(data) != w*h:
            raise ValueError('Numeric maze has missing or duplicate cells')
    else:
        # mms ASCII map, e.g. +---+---+ then |   |   | then +   +---+
        if len(lines) < 3 or len(lines)%2 != 1:
            raise ValueError('ASCII maze must have 2*height+1 rows')
        h = (len(lines)-1)//2
        if (len(lines[0])-1)%4:
            raise ValueError('ASCII maze row width must equal 4*width+1')
        w = (len(lines[0])-1)//4
        if w < 1 or any(len(line) != 4*w+1 for line in lines):
            raise ValueError('ASCII maze rows are not rectangular')
        data = {}
        for y in range(h):
            r = 2*(h-1-y)
            for x in range(w):
                n = int(lines[r][4*x+2] != ' ')
                s = int(lines[r+2][4*x+2] != ' ')
                west = int(lines[r+1][4*x] != ' ')
                east = int(lines[r+1][4*x+4] != ' ')
                data[(x,y)] = (n,east,s,west)
    for (x,y), sides in data.items():
        for d,(dx,dy) in enumerate(DIRECTIONS):
            xx,yy=x+dx,y+dy
            if (xx,yy) in data:
                if sides[d] != data[(xx,yy)][(d+2)%4]:
                    raise ValueError(f'Asymmetric wall {(x,y)} {NAMES[d]}')
            elif sides[d] != 1:
                raise ValueError(f'Unclosed outer boundary {(x,y)} {NAMES[d]}')
    return w,h,data


def goal_for(file,w,h):
    path = Path(file).with_suffix('.goal')
    if path.exists():
        fields = [int(s) for s in re.findall(r'-?\d+',path.read_text())]
        if len(fields)==2:
            x0,y0=fields; x1,y1=x0,y0
        elif len(fields)==4:
            x0,y0,x1,y1=fields
        else:
            raise ValueError(f'{path}: expected x,y or x0,y0,x1,y1')
    else:
        print(f'WARNING: {path.name} missing; using default centre')
        x0,y0,x1,y1=(w-1)//2,(h-1)//2,w//2,h//2
    if not (0 <= x0 <= x1 < w and 0 <= y0 <= y1 < h):
        raise ValueError(f'{path}: goal outside maze')
    return {(x,y) for x in range(x0,x1+1) for y in range(y0,y1+1)}, (x0,y0,x1,y1)


def open_neighbors(data,p):
    x,y=p
    for d,(dx,dy) in enumerate(DIRECTIONS):
        q=x+dx,y+dy
        if q in data and data[p][d]==0:
            yield q


def reachable(data,start):
    seen={start}; q=deque([start])
    while q:
        for p in open_neighbors(data,q.popleft()):
            if p not in seen:
                seen.add(p);q.append(p)
    return seen


def wall_follower(data,goal,steps=500):
    pos=(0,0); heading=0; history=[pos]
    if pos in goal:
        return True,0,history
    for i in range(steps):
        # faithfully reproduce example_wallfollow.c: left, front, right, U-turn
        for delta in (-1,0,+1,2):
            nd=(heading+delta)%4
            if data[pos][nd]==0:
                heading=nd;break
        else:
            return False,i,history
        dx,dy=DIRECTIONS[heading]
        pos=(pos[0]+dx,pos[1]+dy)
        if pos not in data:
            raise AssertionError('Follower exited maze')
        history.append(pos)
        if pos in goal:
            return True,i+1,history
    return False,steps,history


def ascii_maze(w,h,data):
    out=[]
    for y in range(h-1,-1,-1):
        out.append('+' + ''.join(('---' if data[(x,y)][0] else '   ')+'+' for x in range(w)))
        out.append(''.join(('|' if data[(x,y)][3] else ' ')+ '   ' for x in range(w)) + ('|' if data[(w-1,y)][1] else ' '))
    out.append('+' + ''.join(('---' if data[(x,0)][2] else '   ')+'+' for x in range(w)))
    return '\n'.join(out)+'\n'


def custom_data():
    w=h=8
    # Begin with every edge walled, then open passages. The goal is reached
    # from a branch on the RIGHT of the northbound left-wall follower.
    d={(x,y):[1,1,1,1] for y in range(h) for x in range(w)}
    def connect(a,b):
        x,y=a; dx,dy=b[0]-x,b[1]-y
        assert abs(dx)+abs(dy)==1
        direction=DIRECTIONS.index((dx,dy))
        d[a][direction]=0;d[b][(direction+2)%4]=0
    # Start cell only exits to the north (3 starting walls).
    connect((0,0),(0,1))
    # Outer rectangular loop, with a continuous left-hand boundary.
    for y in range(1,h-1):connect((0,y),(0,y+1))
    for x in range(w-1):connect((x,h-1),(x+1,h-1))
    for y in range(1,h-1):connect((w-1,y),(w-1,y+1))
    for x in range(w-1):connect((x,1),(x+1,1))
    # Separate passage to the bottom row, outside the center goal.
    connect((7,1),(7,0))
    for x in range(1,7): connect((x,0),(x+1,0))
    # Interior entry via side branch the wall follower ignores.
    connect((0,3),(1,3))
    # Interior: open connected cell rows and alternate vertical joints to
    # make a reachable goal while preserving outside loop behaviour.
    for y in range(2,7):
        for x in range(1,6):connect((x,y),(x+1,y))
    for y in range(2,6):
        for x in range(1,7):
            if x in (1,3,5):connect((x,y),(x,y+1))
    # Connect interior bottom row and ring without affecting goal trap.
    connect((2,1),(2,2))
    return w,h,{k:tuple(v) for k,v in d.items()}


def make_custom(target):
    w,h,d=custom_data()
    goal={(4,4)}
    seen=reachable(d,(0,0))
    assert len(seen)==w*h, f'Maze has unreachable cells: {w*h-len(seen)}'
    success,steps,_=wall_follower(d,goal)
    assert not success, f'Follower reached goal in {steps} steps: invalid trap'
    path=Path(target);path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(ascii_maze(w,h,d),encoding='utf-8')
    path.with_suffix('.goal').write_text('4,4,4,4\n',encoding='ascii')
    print(f'CREATED {path} and {path.with_suffix(".goal")}')
    print(f'VALIDATED: all {w*h} cells reachable; wall follower misses goal in {steps} simulated moves')


def verify(file):
    w,h,data=parse_maze(file)
    goal,gcoords=goal_for(file,w,h)
    seen=reachable(data,(0,0))
    success,steps,history=wall_follower(data,goal)
    print(f'MAZE {file}: {w}x{h}, goal={gcoords}, reachable={len(seen)}/{w*h}')
    print(f'LEFT-HAND FOLLOWER: {"REACHED GOAL" if success else "DID NOT REACH GOAL"} within {steps} steps; {len(set(history))} unique visited cells')
    if len(seen)<w*h:print('WARNING: Maze contains inaccessible cells')
    return (w,h,data)


def crc16(line,crc):
    for byte in line.encode('ascii'):
        crc ^= (byte << 8)
        for _ in range(8):
            crc=(((crc<<1)^0x1021) if crc & 0x8000 else (crc<<1)) & 0xFFFF
    return crc


def check_dump(maze_file,log_file,expected=3):
    w,h,truth=parse_maze(maze_file)
    lines=Path(log_file).read_text(encoding='utf-8-sig',errors='replace').splitlines()
    maps=[];i=0;errors=[]
    while i<len(lines):
        line=lines[i].strip()
        if not line.startswith('@MAP '):
            i+=1;continue
        head=line
        if not re.search(rf'\bw={w}\b',head) or not re.search(rf'\bh={h}\b',head):
            errors.append('Dump header dimensions do not match maze')
        if not re.search(r'\bteam=T22\b',head):
            errors.append('Dump header team is not T22')
        crc=0xffff;records={};i+=1;end=None;count=0
        while i<len(lines):
            item=lines[i].strip()
            if item.startswith('@MAP '):
                errors.append('Nested @MAP without @END')
                break
            if item.startswith('@END '):
                end=item;i+=1;break
            if item.startswith('@C '):
                crc=crc16(item,crc)
                m=re.fullmatch(r'@C\s+(\d+)\s+(\d+)\s+([01?])\s+([01?])\s+([01?])\s+([01?])',item)
                if not m:
                    errors.append(f'Malformed dump cell: {item}')
                else:
                    x,y=map(int,m.groups()[:2]);sides=m.groups()[2:];count+=1
                    if (x,y) in records:errors.append(f'Duplicate dump cell {(x,y)}')
                    records[(x,y)]=sides
                    if (x,y) not in truth:errors.append(f'Out-of-bounds dump cell {(x,y)}')
                    else:
                        for direction,(actual,reported) in enumerate(zip(truth[(x,y)],sides)):
                            if reported != '?' and int(reported)!=actual:
                                errors.append(f'WRONG WALL {(x,y)} {NAMES[direction]}: dump={reported}, actual={actual}')
            i+=1
        else:
            errors.append('Missing @END')
        if end:
            m=re.fullmatch(r'@END n=(\d+) crc=([0-9a-fA-F]+)',end)
            if not m:errors.append(f'Invalid end marker {end}')
            else:
                if int(m.group(1))!=count:errors.append('@END cell count mismatch')
                if int(m.group(2),16)!=crc:errors.append('CRC16 mismatch')
        missing=set(truth)-set(records)
        if missing:errors.append(f'Dump missing {len(missing)} cells')
        if count!=w*h:errors.append(f'Dump has {count}, expected {w*h} cells')
        # Any shared edge observed by both endpoints must agree (including if ? on one side,
        # though a one-sided observation is allowed by dump spec).
        for (x,y),sides in records.items():
            for d,(dx,dy) in enumerate(DIRECTIONS):
                neighbor=records.get((x+dx,y+dy))
                if neighbor and sides[d]!='?' and neighbor[(d+2)%4]!='?' and sides[d]!=neighbor[(d+2)%4]:
                    errors.append(f'Shared-edge mismatch {(x,y)} {NAMES[d]}')
        maps.append((count,crc))
    if len(maps)<expected:errors.append(f'Only {len(maps)} dumps; required at least {expected}')
    if errors:
        print(f'FAIL {maze_file} / {log_file}: {len(maps)} dump(s)')
        for item in errors[:30]:print('  - '+item)
        if len(errors)>30:print(f'  - ... {len(errors)-30} additional errors')
        return False
    print(f'PASS {maze_file}: {len(maps)} valid dumps, CRC and all observed walls match')
    print('NOTE: logs/dumps alone do not prove goal->home->speed run; inspect simulator and phase markers.')
    return True


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sp=parser.add_subparsers(dest='command',required=True)
    p=sp.add_parser('make-custom');p.add_argument('--output',default=f'mazes/{CUSTOM}.txt')
    p=sp.add_parser('verify-maze');p.add_argument('maze')
    p=sp.add_parser('prepare');p.add_argument('maze');p.add_argument('--directory',default='.')
    p=sp.add_parser('check-dump');p.add_argument('maze');p.add_argument('log');p.add_argument('--min-dumps',type=int,default=3)
    p=sp.add_parser('test-all');p.add_argument('--mazes',default='mazes');p.add_argument('--logs',default='logs')
    args=parser.parse_args()
    try:
        if args.command=='make-custom':make_custom(args.output)
        elif args.command=='verify-maze':verify(args.maze)
        elif args.command=='prepare':
            w,h,_=verify(args.maze)
            goalpath=Path(args.maze).with_suffix('.goal')
            if not goalpath.is_file():raise ValueError(f'No matching goal file: {goalpath}')
            dest=Path(args.directory)/'mm_goal.txt'
            shutil.copyfile(goalpath,dest)
            print(f'COPIED {goalpath} -> {dest} (local ignored goal file; select corresponding maze in mms)')
        elif args.command=='check-dump':
            if not check_dump(args.maze,args.log,args.min_dumps):sys.exit(1)
        elif args.command=='test-all':
            mazes=list(sorted(Path(args.mazes).glob('*.txt')))
            if not mazes:raise ValueError('No mazes found')
            passed=0
            for path in mazes:
                print('\n'+'-'*55)
                verify(path)
                log=Path(args.logs)/(path.stem+'.log')
                if log.is_file() and check_dump(path,log):passed+=1
                else:
                    if not log.exists():print(f'NOT TESTED: missing {log}')
            print(f'\nRESULT: {passed}/{len(mazes)} have verified map-dump logs')
            if passed!=len(mazes):sys.exit(1)
    except (OSError,ValueError,AssertionError) as ex:
        print('ERROR:',ex,file=sys.stderr);sys.exit(2)

if __name__=='__main__':main()
