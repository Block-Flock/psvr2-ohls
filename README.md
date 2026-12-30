# OpenHouse, built for psvr2-ohls

This branch has no driver in it, only the recipe for a ready-made OpenHouse package. [psvr2-ohls](https://github.com/Block-Flock/psvr2-ohls)
normally builds OpenHouse itself, for the processor it runs on, and only downloads this one if a package for that is missing.
[The workflow](.github/workflows/openhouse.yml) runs on GitHub and puts the result on the
[releases page](https://github.com/Block-Flock/psvr2-ohls/releases).

[OpenHouse](https://github.com/YusufOzmen01/openhouse) is made by YusufOzmen01 and others, MIT. **This is an unofficial build of it**, so
please don't report problems with it there without trying their own release first. It differs from that commit in two ways:

- AVX2 and FMA are off, so that it runs on older processors too.
- It has no firmware in it. Use an official release to flash base stations or dongles.

To move to another version, change `COMMIT` and push. Then put the new address and checksum in `cmake/BundleOpenHouse.cmake` on
`main`. A release that exists is never replaced.
