# NetcodeKit

![NetcodeKit Showcase](assets/preview.png)

> **Made by Rishon.** Anyone can use, modify, and ship this in indie or AAA multiplayer games — just please give credit.

[![Follow on Instagram](https://img.shields.io/badge/Instagram-abricus__games-E4405F?style=for-the-badge&logo=instagram&logoColor=white)](https://www.instagram.com/abricus_games/)
[![Check out CurseForge](https://img.shields.io/badge/CurseForge-abricus__games-F16436?style=for-the-badge&logo=curseforge&logoColor=white)](https://www.curseforge.com/members/abricus_games/projects)

---

### The hard 20% of multiplayer netcode, isolated cleanly

Almost every real-time multiplayer project hits the same three headaches once you leave localhost:
1. Players rubber-band whenever a packet drops because you're not replaying unacknowledged inputs after server correction.
2. Shotguns and snipers feel broken above 70 ms ping unless the server rewinds target hitboxes back to what the shooter actually saw.
3. Sending full `float[4]` quaternions (`16 bytes` per bone/entity) eats packet bandwidth alive.

**NetcodeKit** pulls those exact building blocks out into clean, readable **C++17** (`include/netcode_kit.hpp`) and **C#** (`csharp/NetcodeKit.cs`) with zero socket-library lock-in — plug it straight into ENet, SteamNetworkingSockets, Photon, Unreal, Unity, or Godot:

- **`PredictionBuffer<TInput, TState>`:** Fixed ring buffer that spots server mispredictions and deterministically replays unacked ticks.
- **`LagCompHistory`:** Rolling server hitbox buffer with timestamp interpolation and exact Ray-vs-AABB intersection for hitscan rewind.
- **`PackQuaternion32` / `UnpackQuaternion32`:** Smallest-three quaternion compression (`128 bits -> 32 bits`) keeping sub-0.1° accuracy.

---

### Quick verification

```bash
python tools/test_netcode_math.py
```

---

### Support & Credits

- **Made by Rishon** — free for anyone to use with credit.
- Follow **`abricus_games`** on [Instagram](https://www.instagram.com/abricus_games/) and check out **`abricus_games`** on [CurseForge](https://www.curseforge.com/members/abricus_games/projects).
- MIT License — see [LICENSE](LICENSE).
