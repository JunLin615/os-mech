# Optical input provenance

This engineering study uses numerical Sellmeier coefficients from the public OS Optics snapshot, version 0.19.0, file `tests/material_catalog36.py`, constants BK7 and F2. Its fixture labels these plausible design data. They carry no supplier qualification.

The Project field semantics follow the public OS Optics local API and `tests/test_diffraction_grating.py`, `tests/test_sampled_sources.py` and `tests/declared_helpers.py`. Mechanical documents follow the public OS Mech protocol. Custom dimensions and nominal hardware are study assumptions. This fixture exercises geometry at the nominal pose.

The following upstream notice is retained for OS Optics.

MIT License

Copyright (c) 2026 JunLin615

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
