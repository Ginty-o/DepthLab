"""Consensus from short observations. Suppress contradictory binocular matches."""
import sys
import numpy as np
from finish28 import blur
from patch28 import peak


def consensus(blocks,levels):
    # Each viewing interval can favour a distinct visible layer. Keep peaks separate.
    pooled=np.zeros(blocks.shape[1:],'f')
    winners=[]
    for raw in blocks:
        s,w=blur(raw.astype('f'),1.15)
        corr=s/np.maximum(1,w)
        top=corr.max(0)
        # Clip the negative impact of shadowed views. Do not reward isolated spikes.
        weight=np.clip(w/7,0,1)*np.clip((top-.12)/.46,0,1)
        vote=np.maximum(0,corr)**2
        pooled[0]+=vote*weight
        pooled[1]+=weight
        winners.append(np.where(top>.40,levels[corr.argmax(0)],np.nan))
    pooled[0]=np.sqrt(pooled[0]*pooled[1])
    h,_=peak(pooled,levels,.55,.25)
    print('blocks with competing peaks >1 mm apart',np.mean(
        (np.max(np.nan_to_num(winners,nan=-9),0)-np.min(np.nan_to_num(winners,nan=9),0))>1))
    print('three agreeing',np.mean((abs(np.stack(winners)-h)<.35).sum(0)>=3))
    return pooled


if __name__=='__main__':
    data=dict(np.load(sys.argv[1]))
    blocks=np.load(sys.argv[2])['blocks']
    pooled=consensus(blocks,data['heights'])
    # Store two score channels so finish28 can sum training while holding validation fixed.
    data['scores'][0]=pooled
    data['scores'][1]=0
    with open(sys.argv[3],'xb') as out:
        np.savez(out,**data)
