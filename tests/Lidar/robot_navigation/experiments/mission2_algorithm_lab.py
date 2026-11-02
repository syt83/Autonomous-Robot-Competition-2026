"""Offline CLI: one MCTS decision, self-play training, held-out toy evaluation."""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import sys
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'mission2'))  # mission2.controller
from robot_navigation.mission2_tactical_sim import TacticalConfig,reset
from robot_navigation.mission2_mcts_experiment import SearchConfig,TacticalMCTS
from robot_navigation.mission2_selfplay_experiment import PPOConfig,train,save_training,load_policy,evaluate


def load_config(path):
    data=yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data,dict) or set(data)!={'simulation','search','training'}:
        raise ValueError('expected simulation/search/training sections')
    values=dict(data['simulation'])
    values['bounds']=tuple(values['bounds'])
    return TacticalConfig(**values),SearchConfig(**data['search']),PPOConfig(**data['training'])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=['mcts','train','evaluate'])
    parser.add_argument('--config',type=Path,default=Path(__file__).resolve().parents[1]/'config/mission2_algorithm_lab.yaml')
    parser.add_argument('--episodes',type=int)
    parser.add_argument('--output',type=Path,help='new JSON file; never overwritten')
    parser.add_argument('--policy',type=Path)
    args=parser.parse_args()
    sim,search,training=load_config(args.config)
    if args.episodes is not None and args.episodes<1:
        parser.error('--episodes must be positive')
    if args.mode=='mcts':
        result=TacticalMCTS(sim,search).choose(reset(sim))
        print(json.dumps({'action':result.action.name,'visits':result.visits,'values':result.values,
                          'warning':'toy tactical model; no motors'},indent=2))
    elif args.mode=='train':
        if args.output is None:
            parser.error('train requires --output (new artifact path)')
        if args.output.exists():
            parser.error('--output already exists; choose a new path')
        if args.episodes is not None:
            training=replace(training,episodes=args.episodes)
        result=train(sim,training)
        save_training(result,args.output,sim,training)
        print(json.dumps({'artifact':str(args.output),'history':result.history,
                          'warning':'training execution does not establish learned performance'},indent=2))
    else:
        if args.policy is None:
            parser.error('evaluate requires --policy')
        policy,trained_sim=load_policy(args.policy)
        print(json.dumps(evaluate(policy,trained_sim,args.episodes or 4),indent=2))


if __name__=='__main__':
    main()
