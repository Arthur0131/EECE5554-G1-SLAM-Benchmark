"""Unchanged FPM PPO actor weights, independent of RSL-RL runner versions."""
import torch


def load_actor(checkpoint, device):
    actor = torch.nn.Sequential(
        torch.nn.Linear(201,512),torch.nn.ELU(),torch.nn.Linear(512,256),torch.nn.ELU(),
        torch.nn.Linear(256,128),torch.nn.ELU(),torch.nn.Linear(128,29)).to(device)
    source=torch.load(checkpoint,map_location=device,weights_only=True)['model_state_dict']
    weights={k.removeprefix('actor.'):v for k,v in source.items() if k.startswith('actor.')}
    actor.load_state_dict(weights,strict=True)
    if any('normalizer' in k for k in source):
        raise RuntimeError('Checkpoint has normalization parameters; explicit migration needed')
    return actor.eval()
