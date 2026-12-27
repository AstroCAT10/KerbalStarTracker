"""Independent reference check of sparse median indexing and histogram traversal.
Does not execute the C# implementation or replace the C# regression suite.
"""
import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

R = 10
TARGET = 221

def reflected(x, n):
    while x < 0 or x >= n:
        x = -x-1 if x < 0 else 2*n-x-1
    return x

def sparse_patch(image, x0, y0, pw, ph):
    h, w = image.shape
    values, rank = np.unique(image, return_inverse=True)
    rank = rank.reshape(h, w)
    rw, rh = pw+2*R, ph+2*R
    source = np.array([[rank[reflected(y0-R+y,h),reflected(x0-R+x,w)]
                        for x in range(rw)] for y in range(rh)])
    hist = np.zeros(len(values), dtype=int)
    coarse = np.zeros((len(values)+63)//64, dtype=int)
    group = less = 0
    def add(z,d):
        nonlocal less
        g = z >> 6
        hist[z] += d
        coarse[g] += d
        if g < group: less += d
    def median():
        nonlocal group,less
        while less >= TARGET:
            group -= 1
            less -= coarse[group]
        while less+coarse[group] < TARGET:
            less += coarse[group]
            group += 1
        z,c = group<<6,less
        while c+hist[z] < TARGET:
            c += hist[z]
            z += 1
        return values[z]
    for z in source[:21,:21].flat: add(z,1)
    result = np.empty((ph,pw), dtype=int)
    x = 0
    for j in range(ph):
        d = 1 if j%2==0 else -1
        for i in range(pw):
            result[j,x] = median()
            if i == pw-1: break
            rem, new = x+(0 if d==1 else 20), x+(21 if d==1 else -1)
            for dy in range(21):
                r,z = source[j+dy,rem],source[j+dy,new]
                if r != z: add(r,-1); add(z,1)
            x += d
        if j+1 < ph:
            for dx in range(21):
                r,z = source[j,x+dx],source[j+21,x+dx]
                if r != z: add(r,-1); add(z,1)
    ref=np.median(sliding_window_view(values[source],(21,21)),axis=(-2,-1)).astype(int)
    np.testing.assert_array_equal(result,ref)
    return pw*ph

if __name__=='__main__':
    rng=np.random.default_rng(125)
    count=0
    for img in [np.zeros((64,96),dtype=int),rng.integers(0,256,(64,96)),
                rng.integers(0,2550001,(64,96)),rng.integers(0,7,(64,96))]:
        for x,y,w,h in [(4,8,35,38),(-6,-9,25,32),(83,52,30,27),(28,25,48,49),(6,6,1,1)]:
            count += sparse_patch(img,x,y,w,h)
    print(f'PASS: {count} sparse medians exactly equal brute force (including reflected edges).')
