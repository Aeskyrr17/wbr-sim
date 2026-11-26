# RMUC2027 battlefield MJCF

Load `model.xml` with this directory as the component root. XML includes and
assets use relative paths. The field uses metres, Z up, and the supplied
centered coordinate frame.

The model retains the field meshes, slopes, platforms, steps and traversable
robot tunnels. Side openings and wall-foot gaps are closed; the ripple roads
use height fields for contact. These closures and the two dock fixtures are
simulation additions. Visual and collision geometry are defined by the field
XML files, with supplemental collision patches for the original surfaces.

The model uses static fusion. Address named geoms and sites rather than static
body IDs or names. Source attribution and license information are
recorded in `provenance.json`.

The directly loadable scene uses `arena_assets.xml` and `arena_geoms.xml`.
Small visual meshes are embedded in the asset XML with their original vertex
and face order. Sixteen visual meshes not referenced by the surface-repair
face index were simplified; the collision geometry is unchanged. Historical
source information, current storage and validation limits are
recorded separately in `provenance.json` under `runtime_optimization`.
