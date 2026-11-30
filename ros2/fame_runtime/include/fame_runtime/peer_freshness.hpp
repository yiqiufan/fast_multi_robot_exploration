#pragma once
namespace fame_runtime {
// The FAME swarm timer already treats peer state older than 0.2 s as stale.
inline bool fresh_peer_role(double received_stamp, double now) {
  return received_stamp > 0.0 && received_stamp <= now && now - received_stamp <= 0.2;
}
}
