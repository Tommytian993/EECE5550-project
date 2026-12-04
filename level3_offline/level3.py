"""Offline blocked-aisle experiment; no ROS or Gazebo required."""
from pathlib import Path
from itertools import permutations, combinations
from heapq import heappush, heappop
import math
import csv
import argparse
import numpy as np
from scipy.ndimage import distance_transform_edt
from PIL import Image
import yaml
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parent
META = yaml.safe_load((ROOT/'orchard_navigation.yaml').read_text())
RES = META['resolution']
OX, OY, _ = META['origin']
image = np.flipud(np.asarray(Image.open(ROOT/'orchard_navigation.pgm').convert('L')))
# Unknown cells are not traversable; inflate using circumscribed robot radius.
STATIC = (1.0 - image.astype(float) / 255.0) >= META["free_thresh"]
RADIUS = math.hypot(.32,.30)+.01
POINTS = {p['name']:(p['x'],p['y']) for p in yaml.safe_load((ROOT/'patrol_points.yaml').read_text())['waypoints']}
NAMES = list(POINTS)
MOVES = [(i,j,math.hypot(i,j)*RES) for i in (-1,0,1) for j in (-1,0,1) if i or j]

def cell(xy):
    return (math.floor((xy[1]-OY)/RES+1e-9),math.floor((xy[0]-OX)/RES+1e-9))

def xy(c):
    return (OX+(c[1]+.5)*RES, OY+(c[0]+.5)*RES)

def grid(box=None):
    occupied = STATIC.copy()
    if box:
        x,y = box
        yy,xx=np.indices(occupied.shape)
        occupied |= (abs(OX+(xx+.5)*RES-x)<=.5)&(abs(OY+(yy+.5)*RES-y)<=.5)
    return distance_transform_edt(~occupied)*RES <= RADIUS

def astar(blocked,start,goal):
    s,g=cell(start),cell(goal)
    h,w=blocked.shape
    def free(c): return 0<=c[0]<h and 0<=c[1]<w and not blocked[c]
    if not free(s) or not free(g): return math.inf,[]
    def heuristic(c):return math.hypot(c[0]-g[0],c[1]-g[1])*RES
    Q=[(heuristic(s),0,s)];dist={s:0};parent={}
    while Q:
        _,cost,c=heappop(Q)
        if cost>dist[c]+1e-9:continue
        if c==g:
            path=[c]
            while c!=s:c=parent[c];path.append(c)
            return cost,[xy(c) for c in reversed(path)]
        for i,j,d in MOVES:
            n=(c[0]+i,c[1]+j)
            if not free(n):continue
            if i and j and (not free((c[0]+i,c[1])) or not free((c[0],c[1]+j))):continue
            new=cost+d
            if new<dist.get(n,math.inf)-1e-9:
                dist[n]=new;parent[n]=c;heappush(Q,(new+heuristic(n),new,n))
    return math.inf,[]

def matrix(blocked,start,goals):
    positions={'start':start,**{n:POINTS[n] for n in goals}}
    costs={};paths={}
    for a,b in permutations(positions,2):
        if b=='start':continue
        costs[a,b],paths[a,b]=astar(blocked,positions[a],positions[b])
    return costs,paths

def length(order,cost):
    return sum(cost[a,b] for a,b in zip(['start',*order],order))

def optimize(baseline,cost):
    remaining=list(baseline);nn=[];current='start'
    while remaining:
        n=min(remaining,key=lambda p:cost[current,p])
        nn.append(n);remaining.remove(n);current=n
    best=min([list(baseline),nn],key=lambda p:length(p,cost))
    while True:
        candidates=[best[:i]+best[i:j+1][::-1]+best[j+1:] for i,j in combinations(range(len(best)),2)]
        new=min([best,*candidates],key=lambda p:length(p,cost))
        if length(new,cost)>=length(best,cost)-1e-9: return best
        best=new

def scenario(start,box):
    original=grid();before,paths=matrix(original,start,NAMES)
    order=optimize(NAMES,before);checkpoint=order[0];pending=order[1:]
    if any(math.dist(box,p)<1.0 for p in [start,*POINTS.values()]):raise ValueError('Box too close to start or goal')
    after_grid=grid(box);cost,postpaths=matrix(after_grid,POINTS[checkpoint],pending)
    new=optimize(pending,cost)
    prefix=before['start',checkpoint]
    return order,new,prefix+length(pending,cost),prefix+length(new,cost),before,cost,paths,postpaths,after_grid

def draw(start,box,case,out):
    order,new,retain,reorder,before,cost,paths,postpaths,blocked=case
    fig,axes=plt.subplots(1,3,figsize=(14,4.5),layout='constrained')
    extent=(OX,OX+STATIC.shape[1]*RES,OY,OY+STATIC.shape[0]*RES)
    for ax,title,g,route in zip(axes,['Original optimized route',f'Retain order: {retain:.2f} m',f'Reorder: {reorder:.2f} m'],[grid(),blocked,blocked],[order,order[1:],new]):
        ax.imshow(g,cmap='Greys',origin='lower',extent=extent,alpha=.3)
        ax.imshow(np.ma.masked_where(~STATIC,STATIC),cmap='Greys',origin='lower',extent=extent,vmin=0,vmax=1)
        ax.scatter(*start,c='black',marker='s',label='Start')
        ax.scatter(*zip(*POINTS.values()),c='#087e8b',zorder=5)
        for i,(n,p) in enumerate(POINTS.items(),1):ax.annotate(str(i),p,xytext=(5,6),textcoords='offset points',weight='bold')
        if ax is axes[0]:
            legs=zip(['start',*route],route); lookup=paths
        else:
            ax.add_patch(Rectangle((box[0]-.5,box[1]-.5),1,1,color='#bf3030',label='New obstacle'))
            prefix=paths['start',order[0]]
            ax.plot(*zip(*prefix),color='gray',ls='--',lw=2,label='Completed leg')
            legs=zip(['start',*route],route);lookup=postpaths
        for a,b in legs:
            path=lookup[a,b]
            if path:ax.plot(*zip(*path),color='#1261a0',lw=2)
        ax.set(xlim=(-1,10),ylim=(-4,5),xlabel='x (m)',ylabel='y (m)',title=title,aspect='equal')
        ax.grid(alpha=.15)
    fig.suptitle('Offline A* experiment • inflated occupancy map • goal labels follow YAML order')
    fig.savefig(out,dpi=180);plt.close(fig)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--box',nargs=2,type=float,default=[5.5,1.0])
    ap.add_argument('--start',nargs=2,type=float,default=[0,0])
    ap.add_argument('--output',type=Path,default=ROOT/'results')
    args=ap.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    case=scenario(tuple(args.start),tuple(args.box))
    order,new,retain,reorder,before,cost,*_=case
    if not all(map(math.isfinite,[retain,reorder])):raise SystemExit('At least one route is unreachable; pick a different obstacle.')
    print('Initial:',order,'\nRetain:',order,'\nReorder:',[order[0],*new])
    print(f'Initial obstacle-free route: {length(order,before):.3f} m')
    print(f'Retain: {retain:.3f} m; replan: {reorder:.3f} m; savings: {(retain-reorder)/retain*100:.2f}%')
    with (args.output/'comparison.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['method','route','predicted_distance_m','goals_reachable'])
        for method,r,l in [('initial',order,length(order,before)),('retain',order,retain),('reorder',[order[0],*new],reorder)]:w.writerow([method,' -> '.join(r),l,len(r)])
    with (args.output/'costs.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['phase','from','to','distance_m'])
        for phase,m in [('before',before),('after',cost)]:
            for (a,b),d in m.items():w.writerow([phase,a,b,d])
    draw(tuple(args.start),tuple(args.box),case,args.output/'routes.png')
if __name__=='__main__':main()
