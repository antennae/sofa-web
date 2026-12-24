"""Make a smooth visual surface for a robot that ships without one.

Takes the boundary of a tetrahedral VTK mesh, Loop-subdivides it (which also
rounds off the coarse facets) and writes a binary STL. The result is in the
same coordinates as the VTK file, so the scene applies the same rotation and
translation to it as to the tetrahedra.

Usage: python make_visual.py in.vtk out.stl [iterations=2]
"""
import sys
import numpy as np
import meshio
import pymeshlab

src, dst = sys.argv[1], sys.argv[2]
iterations = int(sys.argv[3]) if len(sys.argv) > 3 else 2

# some SOFA example meshes are XML (.vtu) files named .vtk
is_xml = open(src, "rb").read(8).lstrip().startswith(b"<")
mesh = meshio.read(src, file_format="vtu" if is_xml else None)
tets = np.vstack([c.data for c in mesh.cells if c.type == "tetra"])
# boundary = faces that belong to exactly one tetrahedron
corners = np.vstack([tets[:, [0, 2, 1]], tets[:, [0, 1, 3]], tets[:, [1, 2, 3]], tets[:, [0, 3, 2]]])
_, first, count = np.unique(np.sort(corners, axis=1), axis=0, return_index=True, return_counts=True)
faces = corners[first[count == 1]]
ms = pymeshlab.MeshSet()
ms.add_mesh(pymeshlab.Mesh(np.asarray(mesh.points, dtype=np.float64), faces))
ms.meshing_remove_unreferenced_vertices()
ms.meshing_re_orient_faces_coherently()
ms.meshing_surface_subdivision_loop(iterations=iterations, threshold=pymeshlab.PercentageValue(0))
ms.save_current_mesh(dst, binary=True)
m = ms.current_mesh()
print(f"{dst}: {m.vertex_number()} vertices, {m.face_number()} triangles")
