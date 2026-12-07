# netcodecs

Single-header audio decoders used by the DLNA renderer (`main/dlna.c`), copied unchanged:

| File | Project | Version | Licence | SHA-256 |
|---|---|---|---|---|
| `minimp3.h` | [lieff/minimp3](https://github.com/lieff/minimp3) | master, fetched 2026-11-28 | CC0 1.0 | `eb4b44812cfe77a358aa1820462cc877473a8d97206009ebecd18b60a123875a` |
| `dr_flac.h` | [mackron/dr_libs](https://github.com/mackron/dr_libs) | 0.13.5 | Public domain (Unlicense) or MIT No Attribution | `bd569c910a7c465e481fd50af84e2871e81e2154e30ac510d98f953cc0d5a546` |

`netcodecs.c` holds the implementations (`MINIMP3_NO_SIMD`, `DR_FLAC_NO_STDIO`, `DR_FLAC_NO_OGG`). AAC (ADTS, HE-AAC)
uses the FAAD2 copy in `components/faad2`, which the DAB+ receiver already needs.
