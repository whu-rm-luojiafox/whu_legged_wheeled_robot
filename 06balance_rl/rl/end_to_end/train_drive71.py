"""PPO run, independent of the selected V7 simulator."""
import argparse
from unittest.mock import patch
import focus6
from rough71 import BlockingTask, capture_low
from train_drive6 import train

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--tag',default='rough71_a')
    p.add_argument('--iters',type=int,default=60)
    p.add_argument('--seed',type=int,default=710812)
    p.set_defaults(n=320,save=20,curriculum=1,lr=.00023,std=.14,focus=True,
                   clean_landing=True,stairs=False,init='runs/rough61_b/checkpoint_80.pt',
                   blocking_task='rough71.py',low_bank=True)
    with patch.object(focus6,'FocusTask',BlockingTask),patch.object(focus6,'capture',capture_low):
        train(p.parse_args())
