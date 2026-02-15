import torch
import torch.nn as nn
import torch.nn.functional as f
from torch.utils.data import DataLoader, TensorDataset
from torch import distributions


class BackboneNetwork(nn.Module):
    def __init__(self, in_features, hidden_dimensions, out_features, dropout):
        super().__init__()
        self.layer1 = nn.Linear(in_features, hidden_dimensions)
        self.layer2 = nn.Linear(hidden_dimensions, hidden_dimensions)
        self.layer3 = nn.Linear(hidden_dimensions, out_features)
        self.dropout = nn.Dropout(dropout)

    def forward(self, x):
        x = self.layer1(x)
        x = f.relu(x)
        x = self.dropout(x)
        x = self.layer2(x)
        x = f.relu(x)
        x = self.dropout(x)
        x = self.layer3(x)
        return x


class ActorCritic(nn.Module):
    def __init__(self, actor, critic):
        super().__init__()
        self.actor = actor
        self.critic = critic

    def forward(self, state):
        action_pred = self.actor(state)
        value_pred = self.critic(state)
        return action_pred, value_pred


class AgentPPO():
    def __init__(self, state_size, action_size, hidden_dimensions: int = 128, dropout: float = 0.2, batch_size: int = 64, ppo_epochs: int = 10, discount_factor: float = 0.99, epsilon: float = 0.2, entropy_coefficient: float = 0.01, learning_rate: float = 0.0003):
        self.state_size = state_size
        self.action_size = action_size
        self.actor = BackboneNetwork(
            state_size, hidden_dimensions, action_size, dropout)
        self.critic = BackboneNetwork(
            state_size, hidden_dimensions, 1, dropout)
        self.model = ActorCritic(self.actor, self.critic)
        self.optimizer = torch.optim.Adam(
            self.model.parameters(), lr=learning_rate)
        self.batch_size = batch_size
        self.states = []
        self.actions = []
        self.rewards = []
        self.values = []
        self.actions_log_probability = []
        self.dones = []
        self.ppo_epochs = ppo_epochs
        self.discount_factor = discount_factor
        self.epsilon = epsilon
        self.entropy_coefficient = entropy_coefficient

    def get_actor_parameters(self):
        return self.actor.parameters()

    def get_critic_parameters(self):
        return self.critic.parameters()

    def act(self, state):
        with torch.no_grad():
            action_pred, value_pred = self.model(state)
            action_prob = f.softmax(action_pred, dim=-1)
            dist = distributions.Categorical(action_prob)
            action = dist.sample()
            log_prob_action = dist.log_prob(action)
        return action, log_prob_action, value_pred

    def remember(self, state, action, reward, value, actions_log_probability, done):
        self.states.append(state)
        self.actions.append(action)
        self.rewards.append(reward)
        self.values.append(value)
        self.actions_log_probability.append(actions_log_probability)
        self.dones.append(done)

    def clear_memory(self):
        self.states = []
        self.actions = []
        self.rewards = []
        self.values = []
        self.actions_log_probability = []

    def save_model(self, path):
        torch.save(self.model.state_dict(), path)

    def replay(self):
        if len(self.states) < self.batch_size:
            return 0.0, 0.0
        loss = 0
        total_policy_loss = 0
        total_value_loss = 0
        self.states = torch.cat(self.states).detach()
        self.actions = torch.cat(self.actions).detach()
        self.actions_log_probability = torch.cat(
            self.actions_log_probability).detach()
        self.values = torch.cat(self.values).squeeze(-1).detach()
        returns = self.calculate_returns(self.discount_factor)
        advantages = self.calculate_advantages(returns)
        training_results_dataset = TensorDataset(
            self.states,
            self.actions,
            self.actions_log_probability,
            advantages,
            returns)
        batch_dataset = DataLoader(
            training_results_dataset,
            batch_size=self.batch_size,
            shuffle=False)
        for _ in range(self.ppo_epochs):
            for (
                states,
                actions,
                old_log_probs,
                advantages,
                returns
            ) in batch_dataset:
                policy_loss, value_loss = self.update(
                    states,
                    actions,
                    advantages,
                    returns,
                    old_log_probs
                )
                loss = policy_loss + value_loss
                self.optimizer.zero_grad()
                loss.backward()
                self.optimizer.step()
                total_policy_loss += policy_loss.item()
                total_value_loss += value_loss.item()
        self.clear_memory()
        return total_policy_loss / self.ppo_epochs, total_value_loss / self.ppo_epochs

    def update(self, states, actions, advantages, returns, old_log_probs):
        action_pred, value_pred = self.model(states)
        value_pred = value_pred.squeeze(-1)
        action_prob = f.softmax(action_pred, dim=-1)
        probability_distribution_new = distributions.Categorical(
            action_prob)
        entropy = probability_distribution_new.entropy()
        actions_log_probability_new = probability_distribution_new.log_prob(
            actions)
        surrogate_loss = self.calculate_surrogate_loss(
            old_log_probs,
            actions_log_probability_new,
            self.epsilon,
            advantages
        )
        policy_loss, value_loss = self.calculate_losses(
            surrogate_loss,
            entropy,
            entropy_coefficient=self.entropy_coefficient,
            returns=returns,
            value_pred=value_pred
        )
        return policy_loss, value_loss

    def calculate_returns(self, discount_factor):
        returns = []
        cumulative_reward = 0
        for r, done in zip(reversed(self.rewards), reversed(self.dones)):
            if done:
                cumulative_reward = 0
            cumulative_reward = r + cumulative_reward * discount_factor
            returns.insert(0, cumulative_reward)
        returns = torch.tensor(returns)
        # normalize the return
        returns = (returns - returns.mean()) / (returns.std() + 1e-8)
        return returns

    def calculate_advantages(self, returns):
        advantages = returns - self.values
        # Normalize the advantage
        advantages = (advantages - advantages.mean()) / \
            (advantages.std() + 1e-8)
        return advantages

    def calculate_surrogate_loss(
            self,
            actions_log_probability_old,
            actions_log_probability_new,
            epsilon,
            advantages):
        advantages = advantages.detach()
        policy_ratio = (
            actions_log_probability_new - actions_log_probability_old
        ).exp()
        surrogate_loss_1 = policy_ratio * advantages
        surrogate_loss_2 = torch.clamp(
            policy_ratio, min=1.0-epsilon, max=1.0+epsilon
        ) * advantages
        surrogate_loss = torch.min(surrogate_loss_1, surrogate_loss_2)
        return surrogate_loss

    def calculate_losses(
            self, surrogate_loss, entropy, entropy_coefficient, returns, value_pred):
        entropy_bonus = entropy_coefficient * entropy
        policy_loss = -(surrogate_loss + entropy_bonus).sum()
        value_loss = f.smooth_l1_loss(returns, value_pred).sum()
        return policy_loss, value_loss
