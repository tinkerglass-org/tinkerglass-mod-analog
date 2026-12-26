# Credits and licenses

The experiment is part of Tinkerglass Analog under [AGPL-3.0-or-later](../../LICENSE).
Keep the project's [NOTICE](../../NOTICE) including toolya — https://toolya.dev,
[third-party notices](../../THIRD-PARTY-NOTICES) and [analog-n3 license](../../LICENSE.analog-n3).

The [OpenOFDM revision used here](https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/tree/4790ad2bd8a533cefb4eb6c18c078f6cf300b849/dsp)
credits earlynerd and contributors for the Sparrow2 DSP engine.
See its [NOTICE](https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/blob/4790ad2bd8a533cefb4eb6c18c078f6cf300b849/NOTICE).
The Python files used here are individually marked MIT. The separate checkout supplies
`ceva_asm.py`, `ceva_sim.py`, `dsp_container.py`, `dsp_kernels.py`, `fe27_model.py` and `fe27_kernels.py`.
The Analog emitter adapts the FE27 arithmetic, transpose and clamp in
`fused.py` and `native.py`. The bounded transfers and fixed-span startup
adapt the MIT DMA helpers and `build_clean_bootstrap` sequence.

The L1C startup sequence in [n3_dsp_boot.h](../../hook/n3_dsp_boot.h) retains
its GPL-3.0-or-later notice and attribution to TamairNV, via
[OpenOFDM c8a82cb](https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/commit/c8a82cb1898fd1350b9f0ca8afef9d4a1db773e8).

## MIT License

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
