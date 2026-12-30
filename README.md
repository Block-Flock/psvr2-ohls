# OpenHouse, built for psvr2-ohls

This branch has no driver in it, only the recipe for the OpenHouse package that [psvr2-ohls](https://github.com/Block-Flock/psvr2-ohls)
downloads when it is built. [The workflow](.github/workflows/openhouse.yml) runs on GitHub and puts the result on the
[releases page](https://github.com/Block-Flock/psvr2-ohls/releases).

[OpenHouse](https://github.com/YusufOzmen01/openhouse) is made by YusufOzmen01 and others, MIT. **This is an unofficial build of it**, so
please don't report problems with it there without trying their own release first. It differs from that commit in two ways:

- The driver is built three times, for processors with AVX2, with AVX and with SSE4. psvr2-ohls picks one when it starts.
- It has no firmware in it. Use an official release to flash base stations or dongles.

To move to another version, change `COMMIT` and push. Then put the new address and checksum in `cmake/BundleOpenHouse.cmake` on
`main`. A release that exists is never replaced.
