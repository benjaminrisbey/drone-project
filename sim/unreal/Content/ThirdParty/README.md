# Packs from Fab

The Arena's third-party assets: what the pack is, where it came from and its licence. Git keeps
only this README and `files.txt` from this folder. The pack itself is gigabytes, and each of us
claims it on our own Fab account.

| Folder | Pack | What it is | Used in |
| --- | --- | --- | --- |
| `Paragon/` | [Paragon: Agora and Monolith Environment](https://www.fab.com/listings/6f401fb5-88b5-41b4-bf1b-62321414e1f0) (Epic Games) | Paragon's set pieces, props and effects (`ParagonProps/`), Kite Demo foliage (`KiteDemo/`), and its sample scene (`SampleMap/ParagonSample`, lit by `ParagonSample_Daylight` and `Lighting/`). Made for UE 4.19 | Arena: the sample scene as it is |

**Licence:** Paragon is free on Fab from Epic, and its page says the PARAGON trademark may not
name or advertise a game: hence the level's name, Arena.

## Getting it

1. Claim the pack on Fab with your own account, and add it to an Unreal project there (ours is
   called `FabStaging`, on Unreal 5.9).
2. Copy it in, as it is (nothing inside is changed), and check the copy:

   ```bash
   python3 sim/unreal/Scripts/third_party.py copy --fab-staging "<FabStaging folder>"
   python3 sim/unreal/Scripts/third_party.py check
   ```

`check` compares the pack's folder here with `files.txt`, the list of every file the pack should
have and its size; it looks at nothing else in this folder. After adding or updating a pack,
`python3 sim/unreal/Scripts/third_party.py list` writes the list again.

The pack's files still name each other by the folders they had in its own project
(`/Game/ParagonProps/...`). `Config/DefaultEngine.ini`'s `[CoreRedirects]` sends those names here, so
nothing in the pack has to be saved again.
