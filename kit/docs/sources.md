# Catalog provenance and limits

Thread, hardware and material revision 1 uses public examples checked on 2026-12-28.
Process revision 2 checks directed tangency and cutter travel to the probed floor.
The catalog, material and
process IDs are content digests for reproducibility. Preserve the cited source and
product revision when choosing engineering inputs. No inference about supplier
approval, compliance, fit class or allowable loads follows from these nominal models.

## Thread callouts and tooling

- [Guhring's tap drill guide](https://guhring.com/media/support/Decimal-Equivalents-drill-sizes-and-popular-tap-drill-sizes.pdf)
  gives examples for cutting taps. Its M6 × 1 pilot is 5 mm and its M6 × 0.75 pilot
  is 5.25 mm. The kit keeps the pitches separate. For 1/4-20 the #7 drill is
  0.2010 in, converted to 5.1054 mm before rounding. The listed #3 for 1/4-28 is
  0.2130 in. Select the pilot for actual material, engagement, tap type and lead.
- [Guhring's UNC and UNF taps](https://guhring.com/media/catalogs/wjpuzz2oxp3.pdf#page=7)
  distinguish 1/4-20 and 1/4-28. A quarter inch is 6.35 mm. The conversion uses
  [NIST's exact 25.4 mm per inch](https://www.nist.gov/pml/owm/si-units-length).
  Divide 25.4 by threads per inch for pitch. Multiply pitch by starts for lead.
- [Thorlabs SM1](https://www.thorlabs.com/catalogPages/203.pdf#page=1) uses a nominal
  diameter of 1.035 in and 40 TPI. This gives 26.289 mm, 0.635 mm pitch and 5.08 mm
  axial travel in eight single-start turns.
- [Edmund Optics on lens mounts](https://www.edmundoptics.com/knowledge-center/application-notes/imaging/lens-mounts/)
  gives the same 1 in, 32 TPI callout for C and CS. Their registers are 17.526 mm
  and 12.526 mm. A C lens requires 5 mm additional spacing on a CS body. TFL and
  TFL-II have 17.526 mm registers and different threads. S has no common register
  in this source. [Edmund Optics' kinematic mounts](https://www.edmundoptics.com/f/kinematic-c-thread-and-t-thread-optical-mounts/13404/)
  identify S as M12 × 0.5 and T as M42 × 0.75. The T record omits register.
- [MISUMI's AST 6](https://us.misumi-ec.com/pdf/fa/2010/p1445.pdf#page=1) supplies one
  M6 counterbore example with a 6.6 mm passage, 11 mm mouth and 6.5 mm depth.
  Other series or tooling can differ. The
  [Guhring 226-5.000](https://guhring.com/ProductsServices/SizeDetails?EDP=9002260050000)
  supplies the 118° point used in the four-hole fixture.

## Hardware dimensions

| Catalog ID and source | Inputs in mm | Geometric simplification |
| --- | --- | --- |
| [M6-cap, Fabory 07060.060.020](https://www.fabory.com/en_BE/hexagon-socket-head-cap-screw-din-912-steel-plain-8-8-m6x20/p/07060060020) | 20 under head, 10 × 6 head, drive 5 across flats | Full major-diameter shank, solid head |
| [M6-flat, Accu SSK-M6-20-10.9-Z](https://www.accu.co.uk/countersunk-socket-head-screws/495114-SSK-M6-20-10-9-Z) | 20 overall, 12 head, 90° included | Ideal cone to Ø6. The product lists a 3.3 mm countersunk length. The ideal frustum is 3 mm high. |
| [M6-nut, Accu NUT951M6C](https://www.accu.co.uk/hexagon-nuts/766506-NUT951M6C) | 10 across flats, 5.2 high | Sharp corners give 11.547 mm across opposite vertices. The bore is the nominal major diameter. |
| [M6-washer, Fabory 38160.060.001](https://www.fabory.com/en_BE/plain-washer%2C-chamfered-din-125-1b-steel-plain-140-hv-m6/p/38160060001) | 6.4 bore, 12 outside, 1.6 thick | Unchamfered ring |
| [608, NTN](https://eshop.ntn-snr.com/en/product/608-NTN/608) | 8 bore, 22 outside, 7 wide | Occupied annular envelope including voids |
| [LCM095G-03-S, Lee Spring](https://www.leespring.com/product/compression-spring-lcm095g03s-stainless-steel) | 11.99 outside, 0.94 wire, 19 free, 4.55 solid, 4.66 total turns, 1.874 N/mm | Annular envelope or open, uniformly pitched wire. Actual end coils are squared and ground. |

The [internal hex fixture](drivers.md) takes socket depth, phase, driver dimensions
and fit limits from the caller. No drive depth or tool tolerance is inferred from
a thread designation or from the catalog's across-flats dimension.

The joint fixture uses a washer below the plate. A 20 mm screw extends
20 − 12 − 1.6 − 5.2 = 1.2 mm beyond the nut. The catalog sources have different
material and product specifications. Select compatible components separately.

## Density and linear expansion

| Stock and source | Density in kg/m³ | Mean coefficient in µm/(m·K) | Temperature range |
| --- | ---: | ---: | --- |
| [6061, Kaiser Aluminum tube and pipe](https://online.kaiseraluminum.com/depot/PublicProductInformation/Document/1011/Kaiser_Aluminum_Soft_Alloy_Tube.pdf#page=13) | 2700 | 23.6 | 20–100 °C |
| [steel-plate, bauforumstahl heavy plate EPD](https://bauforumstahl.de/wp-content/uploads/2024/02/Structural-Steel-Heavy-Plates-EPD-BFS-20230270-IBG1-EN.pdf#page=3) | 7850 | 12 | unspecified |
| [304L, Alleima Sanmac 304/304L bar](https://www.alleima.com/en/technical-center/material-datasheets/bar-and-hollow-bar/bar/sanmac-304304l/) | 7900 | 16.5 | 30–100 °C |
| [POM-C, Ensinger TECAFORM AH natural](https://www.ensingerplastics.com/en-gb/shapes/acetal-tecaform-ah-natural) | 1410 | 130 longitudinal | 23–60 °C |

Use the density and temperature range of actual stock. The plate fixture borrows the
6061 value as an assumption. A measured coupon is preferable for porous or printed parts.
Use the [process guide](processes.md) for machining and printing references.
