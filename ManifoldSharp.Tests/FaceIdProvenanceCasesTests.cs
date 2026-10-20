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

// FaceIdProvenanceCasesTests.cs — port of src/manifold_tests/face_id_provenance_cases.rs
// (all 7 tests, same inputs, same tolerances), whose header reads:
//
//   Face-ID provenance on single booleans: box and cylinder operands with
//   palette face IDs under union, difference and intersection, coplanar
//   touching cases (shared planes, flush cuts, a cylinder standing on a floor),
//   and batch booleans of translated and rotated operands, each on both the
//   f64 MeshGL64 and the f32 MeshGL path. Each case takes the boolean engine;
//   the tests here run the exact engine and `face_id_provenance_robust.rs` runs
//   the same cases on the robust one. The harness and the invariant live in
//   `face_id_provenance.rs`.

using ManifoldSharp;
using ManifoldSharp.Linalg;

using TUnit.Assertions;
using TUnit.Core;

using static ManifoldSharp.Tests.Registry;

namespace ManifoldSharp.Tests
{
	public class FaceIdProvenanceCasesTests
	{
		internal const double Tol64 = 1e-9;
		internal const double Tol32 = 1e-4;

		internal static void BoxCylinderOps(GlKind k, double tol, BooleanEngine engine)
		{
			Registry reg = new Registry();
			(Manifold b, _) = reg.Import(k, Manifold.Cube(new Vec3(10.0, 10.0, 10.0), false), BoxPalette);
			Manifold cyl = Manifold.Cylinder(14.0, 3.0, 3.0, 32).Translate(new Vec3(5.0, 5.0, -2.0));
			(Manifold c, _) = reg.Import(k, cyl, CylinderPalette);
			foreach (OpType op in new[] { OpType.Add, OpType.Subtract, OpType.Intersect })
			{
				reg.Check(k, b.BooleanWithEngine(c, op, engine), tol, $"box {op} cyl");
				reg.Check(k, c.BooleanWithEngine(b, op, engine), tol, $"cyl {op} box");
			}

			// A cylinder partly outside the box, so curved side meets flat faces.
			Manifold side = c.Translate(new Vec3(4.0, 0.0, 0.0)).Rotate(0.0, 0.0, 15.0);
			foreach (OpType op in new[] { OpType.Add, OpType.Subtract, OpType.Intersect })
			{
				reg.Check(k, b.BooleanWithEngine(side, op, engine), tol, $"box {op} offset cyl");
			}
		}

		internal static void CoplanarTouching(GlKind k, double tol, BooleanEngine engine)
		{
			Registry reg = new Registry();

			// A box resting on a larger box: the top of one is the bottom of the other.
			(Manifold baseM, _) = reg.Import(k, Manifold.Cube(new Vec3(10.0, 10.0, 5.0), false), BoxPalette);
			Manifold top = Manifold.Cube(new Vec3(4.0, 4.0, 4.0), false).Translate(new Vec3(3.0, 3.0, 5.0));
			(top, _) = reg.Import(k, top, Solid(7));
			reg.Check(k, baseM.BooleanWithEngine(top, OpType.Add, engine), tol, "box on box");

			// The same box hanging over an edge: shared plane and shared side planes.
			Manifold over = top.Translate(new Vec3(5.0, -3.0, 0.0));
			reg.Check(k, baseM.BooleanWithEngine(over, OpType.Add, engine), tol, "box over edge");

			// A notch whose cutter top is flush with the base's top and whose ends
			// are flush with the base's sides.
			Manifold cutter = Manifold.Cube(new Vec3(4.0, 10.0, 3.0), false).Translate(new Vec3(3.0, 0.0, 2.0));
			(cutter, _) = reg.Import(k, cutter, BoxPalette);
			reg.Check(k, baseM.BooleanWithEngine(cutter, OpType.Subtract, engine), tol, "flush notch");
			reg.Check(k, baseM.BooleanWithEngine(cutter, OpType.Intersect, engine), tol, "flush overlap");

			// A cylinder standing exactly on a box floor.
			(Manifold floor, uint floorId) = reg.Import(k, Manifold.Cube(new Vec3(20.0, 20.0, 2.0), false), Solid(0));
			Manifold cyl = Manifold.Cylinder(5.0, 3.0, 3.0, 32).Translate(new Vec3(10.0, 10.0, 2.0));
			(cyl, _) = reg.Import(k, cyl, Solid(1));
			Manifold outM = floor.BooleanWithEngine(cyl, OpType.Add, engine);
			GlMesh mesh = reg.Check(k, outM, tol, "cylinder on floor");
			AssertFloorFace(mesh, 2.0, (new Vec2(0.0, 0.0), new Vec2(20.0, 20.0)), tol, floorId, 0);
		}

		internal static void Batch(GlKind k, double tol, BooleanEngine engine)
		{
			Registry reg = new Registry();
			List<Manifold> parts = new List<Manifold>();
			(Manifold b, _) = reg.Import(k, Manifold.Cube(new Vec3(30.0, 30.0, 4.0), false), BoxPalette);
			parts.Add(b);
			for (int i = 0; i < 6; i++)
			{
				double x = 4.0 + (4.5 * i);
				(Manifold cyl, _) = reg.Import(k, Manifold.Cylinder(6.0, 1.5, 1.5, 24), CylinderPalette);

				// Moved and turned after import, so the run transforms are not identity.
				parts.Add(cyl.Rotate(0.0, 0.0, 10.0 * i).Translate(new Vec3(x, 8.0, 4.0)));
				(Manifold cube, _) = reg.Import(k, Manifold.Cube(new Vec3(3.0, 3.0, 3.0), true), BoxPalette);
				parts.Add(cube.Rotate(15.0 * i, 30.0, 0.0).Translate(new Vec3(x, 20.0, 4.0)));
			}

			Manifold union = Manifold.BatchBooleanWithEngine(parts, OpType.Add, engine);
			reg.Check(k, union, tol, "batch union");
			Manifold cut = Manifold.BatchBooleanWithEngine(parts, OpType.Subtract, engine);
			reg.Check(k, cut, tol, "batch difference");
		}

		[Test]
		public void FaceIdProvenanceBoxCylinderOps64() => BoxCylinderOps(GlKind.Gl64, Tol64, EngineExact);

		[Test]
		public void FaceIdProvenanceBoxCylinderOps32() => BoxCylinderOps(GlKind.Gl32, Tol32, EngineExact);

		[Test]
		public void FaceIdProvenanceCoplanarTouching64() => CoplanarTouching(GlKind.Gl64, Tol64, EngineExact);

		[Test]
		public void FaceIdProvenanceCoplanarTouching32() => CoplanarTouching(GlKind.Gl32, Tol32, EngineExact);

		[Test]
		public void FaceIdProvenanceBatch64() => Batch(GlKind.Gl64, Tol64, EngineExact);

		[Test]
		public void FaceIdProvenanceBatch32() => Batch(GlKind.Gl32, Tol32, EngineExact);

		/// <summary>
		/// The import route keeps the input face IDs and reports the reserved original ID per
		/// run; <c>OriginalId()</c> stays -1 because an imported mesh is not itself an
		/// original, as in the reference.
		/// </summary>
		[Test]
		public void FaceIdImportKeepsFaceIdsAndRunOriginalId()
		{
			Registry reg = new Registry();
			(Manifold b, uint id) = reg.Import(GlKind.Gl64, Manifold.Cube(new Vec3(1.0, 1.0, 1.0), false), BoxPalette);
			if (b.OriginalId() != -1)
			{
				Assert.Fail($"original id {b.OriginalId()} != -1");
			}

			MeshGL64 mesh = b.GetMeshGL64(-1);
			if (!mesh.RunOriginalId.SequenceEqual(new[] { id }))
			{
				Assert.Fail($"run original ids [{string.Join(", ", mesh.RunOriginalId)}] != [{id}]");
			}

			List<ulong> faces = mesh.FaceId.Distinct().OrderBy(f => f).ToList();
			if (!faces.SequenceEqual(new ulong[] { 0, 1, 2 }))
			{
				Assert.Fail($"faces [{string.Join(", ", faces)}] != [0, 1, 2]");
			}

			reg.Check(GlKind.Gl64, b, Tol64, "plain import");
		}
	}
}
