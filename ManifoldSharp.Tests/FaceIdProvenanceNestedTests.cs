// Copyright 2026 Lars Brubaker
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// FaceIdProvenanceNestedTests.cs — port of src/manifold_tests/face_id_provenance_nested.rs
// (all 4 tests, same inputs, same tolerances), whose header reads:
//
//   Face-ID provenance through nested booleans, modelled on a design that lost
//   its colours: a thin-walled open box (a shell cut from a block) with eight
//   cylinders standing on its inner floor, re-imported with the colours the
//   boolean recovered, drilled with holes and given small blocks, then
//   re-imported and cut once more; and one flat face carrying two colours, cut
//   across the colour seam. Every level checks the invariant from
//   `face_id_provenance.rs`, the inner floor must keep the shell's colour, and
//   no triangle may straddle a colour seam. Both cases take the boolean engine;
//   `face_id_provenance_robust.rs` runs them on the robust one.

using ManifoldSharp;
using ManifoldSharp.Linalg;

using TUnit.Assertions;
using TUnit.Core;

using static ManifoldSharp.Tests.Registry;

namespace ManifoldSharp.Tests
{
	public class FaceIdProvenanceNestedTests
	{
		private const double Floor = 1.0;

		/// <summary>The inner floor's footprint, inside the walls.</summary>
		private static readonly (Vec2 Lo, Vec2 Hi) Inner = (new Vec2(2.0, 2.0), new Vec2(38.0, 28.0));

		internal static void ShellWithPosts(GlKind k, double tol, BooleanEngine engine)
		{
			Registry reg = new Registry();

			// Level 1: shell (face 0) unioned with posts (face 1) on the inner floor.
			Manifold block = Manifold.Cube(new Vec3(40.0, 30.0, 15.0), false);
			Manifold cavity = Manifold.Cube(new Vec3(36.0, 26.0, 15.0), false).Translate(new Vec3(2.0, 2.0, Floor));
			Manifold shell = block.DifferenceWithEngine(cavity, engine);
			(shell, uint shellId) = reg.Import(k, shell, Solid(0));
			List<Manifold> parts = new List<Manifold> { shell };
			for (int i = 0; i < 4; i++)
			{
				for (int j = 0; j < 2; j++)
				{
					Manifold post = Manifold.Cylinder(8.0, 2.5, 2.5, 32).Translate(new Vec3(
						7.0 + (8.5 * i),
						9.0 + (12.0 * j),
						Floor));
					parts.Add(reg.Import(k, post, Solid(1)).M);
				}
			}

			Manifold level1 = Manifold.BatchBooleanWithEngine(parts, OpType.Add, engine);
			GlMesh mesh1 = reg.Check(k, level1, tol, "level 1 shell + posts");
			AssertFloorFace(mesh1, Floor, Inner, tol, shellId, 0);

			// Level 2: the result, re-imported with its recovered colours, drilled
			// through every post and the floor (face 2), plus blocks standing on the
			// floor in the corners (face 3).
			(Manifold level1Re, uint l1Id) = reg.ImportMesh(k, mesh1);
			Manifold cut = level1Re;
			for (int i = 0; i < 4; i++)
			{
				for (int j = 0; j < 2; j++)
				{
					Manifold hole = Manifold.Cylinder(20.0, 1.0, 1.0, 16).Translate(new Vec3(
						7.0 + (8.5 * i),
						9.0 + (12.0 * j),
						-2.0));
					(hole, _) = reg.Import(k, hole, Solid(2));
					cut = cut.DifferenceWithEngine(hole, engine);
				}
			}

			foreach ((double x, double y) in new[] { (2.0, 2.0), (35.0, 2.0), (2.0, 25.0), (35.0, 25.0) })
			{
				Manifold pad = Manifold.Cube(new Vec3(3.0, 3.0, 3.0), false).Translate(new Vec3(x, y, Floor));
				(pad, _) = reg.Import(k, pad, Solid(3));
				cut = cut.UnionWithEngine(pad, engine);
			}

			GlMesh mesh2 = reg.Check(k, cut, tol, "level 2 holes + pads");
			AssertFloorFace(mesh2, Floor, Inner, tol, l1Id, 0);

			// Level 3: re-imported again, a slot cut through one wall flush with the
			// floor and a rotated rib unioned across the cavity.
			(Manifold level2, uint l2Id) = reg.ImportMesh(k, mesh2);
			Manifold slot = Manifold.Cube(new Vec3(6.0, 4.0, 5.0), false).Translate(new Vec3(17.0, -1.0, Floor));
			(slot, _) = reg.Import(k, slot, BoxPalette);
			Manifold rib = Manifold.Cube(new Vec3(30.0, 1.0, 4.0), true)
				.Rotate(0.0, 0.0, 20.0)
				.Translate(new Vec3(20.0, 15.0, Floor + 2.0));
			(rib, _) = reg.Import(k, rib, Solid(4));
			Manifold level3 = level2
				.DifferenceWithEngine(slot, engine)
				.UnionWithEngine(rib, engine);
			GlMesh mesh3 = reg.Check(k, level3, tol, "level 3 slot + rib");
			AssertFloorFace(mesh3, Floor, Inner, tol, l2Id, 0);
		}

		/// <summary>
		/// One flat face, two colours: two blocks with flush tops are unioned, the result
		/// re-imported with its recovered colours (so one coplanar top spans two face IDs),
		/// then cut across the seam. Simplification must not merge triangles across the
		/// colour seam even though they are coplanar.
		/// </summary>
		internal static void TwoColourPlane(GlKind k, double tol, BooleanEngine engine)
		{
			Registry reg = new Registry();
			(Manifold a, _) = reg.Import(k, Manifold.Cube(new Vec3(10.0, 10.0, 4.0), false), Solid(0));
			Manifold b = Manifold.Cube(new Vec3(10.0, 10.0, 4.0), false).Translate(new Vec3(10.0, 0.0, 0.0));
			(b, _) = reg.Import(k, b, Solid(1));
			Manifold joined = a.UnionWithEngine(b, engine);
			GlMesh mesh = reg.Check(k, joined, tol, "flush blocks");
			(joined, _) = reg.ImportMesh(k, mesh);
			Manifold cut = joined;
			foreach ((double x, double y) in new[] { (10.0, 8.0), (5.0, 5.0) })
			{
				Manifold hole = Manifold.Cylinder(10.0, 1.5, 1.5, 24).Translate(new Vec3(x, y, -2.0));
				(hole, _) = reg.Import(k, hole, Solid(2));
				cut = cut.DifferenceWithEngine(hole, engine);
			}

			Manifold notch = Manifold.Cube(new Vec3(8.0, 3.0, 2.0), false).Translate(new Vec3(6.0, -1.0, 2.0));
			(notch, _) = reg.Import(k, notch, BoxPalette);
			cut = cut.DifferenceWithEngine(notch, engine);

			// A groove across the seam: its walls meet the top at new vertices on the
			// seam that lie on straight lines, which simplification would remove if
			// it ignored the colours.
			Manifold groove = Manifold.Cube(new Vec3(10.0, 1.5, 3.0), false).Translate(new Vec3(5.0, 4.0, 3.0));
			(groove, _) = reg.Import(k, groove, BoxPalette);
			cut = cut.DifferenceWithEngine(groove, engine);
			mesh = reg.Check(k, cut, tol, "cut across the colour seam");

			// Every top triangle left of the seam is colour 0, right of it colour 1.
			List<Vec3> pos = Positions(mesh);
			for (int tri = 0; tri < mesh.NumTri; tri++)
			{
				Vec3[] v = TriVerts(mesh, pos, tri);
				if (!v.All(p => Math.Abs(p.Z - 4.0) <= tol))
				{
					continue;
				}

				ulong want = v.All(p => p.X <= 10.0 + tol) ? 0UL : 1UL;
				if (!(v.All(p => p.X <= 10.0 + tol) || v.All(p => p.X >= 10.0 - tol)))
				{
					Assert.Fail($"top triangle {tri} {v[0]} {v[1]} {v[2]} straddles the colour seam");
				}

				ulong got = mesh.Access.FaceId(tri);
				if (got != want)
				{
					Assert.Fail($"top triangle {tri} {v[0]} {v[1]} {v[2]}: face {got} != {want}");
				}
			}
		}

		[Test]
		public void FaceIdProvenanceNestedShell64() => ShellWithPosts(GlKind.Gl64, 1e-9, EngineExact);

		[Test]
		public void FaceIdProvenanceNestedShell32() => ShellWithPosts(GlKind.Gl32, 1e-4, EngineExact);

		[Test]
		public void FaceIdProvenanceTwoColourPlane64() => TwoColourPlane(GlKind.Gl64, 1e-9, EngineExact);

		[Test]
		public void FaceIdProvenanceTwoColourPlane32() => TwoColourPlane(GlKind.Gl32, 1e-4, EngineExact);
	}
}
