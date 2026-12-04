"""Exploratory synthetic HMM experiment; no game engine is simulated."""
import sys
import numpy as np

rng = np.random.default_rng(int(sys.argv[1]) if len(sys.argv)>1 else 30)
moves = [(0,0),(1,0),(1,-1),(1,1),(0,-1),(0,1),(-1,0),(-1,-1),(-1,1)]
mu = np.array([(0 if a == 0 else (4 if a > 0 else -2.5), 10*b) for a,b in moves])
sigma = np.array([1.75,4.0])
for true_q in (.05,.20,.50):
    scores = np.zeros((2,2))
    n = 0
    for trial in range(40):
        mode = rng.integers(9)
        posts = np.ones((2,9))/9
        sw = .20
        for tick in range(250):
            if rng.random() < true_q:
                mode = rng.integers(9)
            obs = mu[mode] + rng.normal(size=2)*sigma
            like = np.exp(-.5*np.minimum(np.sum(((mu-obs)/sigma)**2,axis=1),60))
            for k in range(2):
                old = posts[k]
                w = sw if k else .20
                q = ((1-w)*old+w/9)*like
                z = q.sum()
                q /= z
                posts[k] = q
                if k:
                    sw = np.clip(.96*sw+.04*(w*like.mean()/z),.03,.75)
                scores[k] += [np.argmax(q)==mode,-np.log(max(q[mode],1e-30))]
            n += 1
    print(true_q,n,scores/n)
