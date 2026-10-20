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

// FaceIdProvenanceRobustTests.cs — port of src/manifold_tests/face_id_provenance_robust.rs
// (all 20 tests, same inputs, same tolerances), whose header reads:
//
//   Face-ID provenance under the robust (rational-arithmetic) boolean engine:
//   the single-boolean and nested cases of `face_id_provenance_cases.rs` and
//   `face_id_provenance_nested.rs` forced onto `BooleanEngine::Robust`; `Auto`
//   with operands that send it to the robust engine on its own (two boxes
//   sharing an edge, imported as a soup, and two overlapping boxes in one
//   self-intersecting mesh, both painted with face IDs that span many
//   non-coplanar triangles); the subtracted operand coming back as backside
//   runs; and a cross-check that for manifold operands the fast and robust
//   engines paint every point of the result with the same colour. Each runs on
//   both the f64 MeshGL64 and the f32 MeshGL path, through the harness in
//   `face_id_provenance.rs`.

using ManifoldSharp;
using ManifoldSharp.Linalg;

using TUnit.Assertions;
using TUnit.Core;

using static ManifoldSharp.Linalg.LinalgFunctions;
using static ManifoldSharp.Tests.Registry;

namespace ManifoldSharp.Tests
{
	public class FaceIdProvenanceRobustTests
	{
		private const double Tol64 = 1e-9;
		private const double Tol32 = 1e-4;
		private const BooleanEngine Auto = BooleanEngine.Auto;

		[Test]
		public void FaceIdProvenanceRobustBoxCylinderOps64() => FaceIdProvenanceCasesTests.BoxCylinderOps(GlKind.Gl64, Tol64, EngineRobust);

		[Test]
		public void FaceIdProvenanceRobustBoxCylinderOps32() => FaceIdProvenanceCasesTests.BoxCylinderOps(GlKind.Gl32, Tol32, EngineRobust);

		[Test]
		public void FaceIdProvenanceRobustCoplanarTouching64() => FaceIdProvenanceCasesTests.CoplanarTouching(GlKind.Gl64, Tol64, EngineRobust);

		[Test]
		public void FaceIdProvenanceRobustCoplanarTouching32() => FaceIdProvenanceCasesTests.CoplanarTouching(GlKind.Gl32, Tol32, EngineRobust);

		[Test]
		public void FaceIdProvenanceRobustBatch64() => FaceIdProvenanceCasesTests.Batch(GlKind.Gl64, Tol64, EngineRobust);

		[Test]
		public void FaceIdProvenanceRobustBatch32() => FaceIdProvenanceCasesTests.Batch(GlKind.Gl32, Tol32, EngineRobust);

		[Test]
		public void FaceIdProvenanceRobustNestedShell64() => FaceIdProvenanceNestedTests.ShellWithPosts(GlKind.Gl64, Tol64, EngineRobust);

		[Test]
		public void FaceIdProvenanceRobustNestedShell32() => FaceIdProvenanceNestedTests.ShellWithPosts(GlKind.Gl32, Tol32, EngineRobust);

		[Test]
		public void FaceIdProvenanceRobustTwoColourPlane64() => FaceIdProvenanceNestedTests.TwoColourPlane(GlKind.Gl64, Tol64, EngineRobust);

		[Test]
		public void FaceIdProvenanceRobustTwoColourPlane32() => FaceIdProvenanceNestedTests.TwoColourPlane(GlKind.Gl32, Tol32, EngineRobust);

		[Test]
		public void FaceIdProvenanceAutoSoupOperand64() => SoupOperand(GlKind.Gl64, Tol64);

		[Test]
		public void FaceIdProvenanceAutoSoupOperand32() => SoupOperand(GlKind.Gl32, Tol32);

		[Test]
		public void FaceIdProvenanceAutoSelfIntersectingOperand64() => SelfIntersectingOperand(GlKind.Gl64, Tol64);

		[Test]
		public void FaceIdProvenanceAutoSelfIntersectingOperand32() => SelfIntersectingOperand(GlKind.Gl32, Tol32);

		/// <summary>
		/// The robust engine's subtracted operand comes back as backside runs, as the fast
		/// engine's does.
		/// </summary>
		[Test]
		public void FaceIdProvenanceRobustDifferenceIsBackside()
		{
			Registry reg = new Registry();
			(Manifold b, _) = reg.Import(GlKind.Gl64, Manifold.Cube(new Vec3(10.0, 10.0, 10.0), false), BoxPalette);
			Manifold cyl = Manifold.Cylinder(14.0, 3.0, 3.0, 32).Translate(new Vec3(5.0, 5.0, -2.0));
			(Manifold c, uint cylId) = reg.Import(GlKind.Gl64, cyl, CylinderPalette);
			foreach (BooleanEngine engine in new[] { EngineExact, EngineRobust })
			{
				GlMesh mesh = new GlMesh(b.BooleanWithEngine(c, OpType.Subtract, engine).GetMeshGL64(-1));
				AssertBackside(mesh, cylId, $"{engine} box - cyl");
			}
		}

		[Test]
		public void FaceIdProvenanceFastAndRobustAgree64() => CrossEngine(GlKind.Gl64, Tol64);

		[Test]
		public void FaceIdProvenanceFastAndRobustAgree32() => CrossEngine(GlKind.Gl32, Tol32);

		[Test]
		public void FaceIdProvenanceRobustRebuildKeepsFaces64() => RebuildKeepsFaces(GlKind.Gl64, Tol64);

		[Test]
		public void FaceIdProvenanceRobustRebuildKeepsFaces32() => RebuildKeepsFaces(GlKind.Gl32, Tol32);

		/// <summary>
		/// Where same-facing coplanar faces of both operands coincide, the robust engine keeps
		/// the first operand's face, for every operation that keeps one.
		/// </summary>
		[Test]
		public void FaceIdProvenanceRobustCoplanarOverlapKeepsFirstOperand()
		{
			Registry reg = new Registry();
			(Manifold baseM, uint baseId) = reg.Import(GlKind.Gl64, Manifold.Cube(new Vec3(10.0, 10.0, 5.0), false), Solid(0));
			Manifold twin = Manifold.Cube(new Vec3(5.0, 5.0, 5.0), false).Translate(new Vec3(5.0, 5.0, 0.0));
			(twin, uint twinId) = reg.Import(GlKind.Gl64, twin, Solid(9));
			(Vec3 P, Vec3 N)[] probes =
			{
				(new Vec3(7.5, 7.5, 5.0), new Vec3(0.0, 0.0, 1.0)),
				(new Vec3(7.5, 7.5, 0.0), new Vec3(0.0, 0.0, -1.0)),
				(new Vec3(10.0, 7.5, 2.5), new Vec3(1.0, 0.0, 0.0)),
				(new Vec3(7.5, 10.0, 2.5), new Vec3(0.0, 1.0, 0.0)),
			};
			foreach (OpType op in new[] { OpType.Add, OpType.Intersect })
			{
				foreach ((Manifold a, Manifold b, (uint, ulong) want) in new[]
				{
					(baseM, twin, (baseId, 0UL)),
					(twin, baseM, (twinId, 9UL)),
				})
				{
					List<Painted> outP = PaintedOf(new GlMesh(a.BooleanWithEngine(b, op, EngineRobust).GetMeshGL64(-1)));
					foreach ((Vec3 p, Vec3 n) in probes)
					{
						List<(uint, ulong)> got = ColoursAt(outP, p, n, Tol64).Select(c => (c.Orig, c.Face)).ToList();
						if (got.Count == 0 || !got.All(c => c == want))
						{
							Assert.Fail($"{op} at {p}: [{string.Join(", ", got)}], expected {want}");
						}
					}
				}
			}
		}

		/// <summary>
		/// Concatenate the exported meshes of <paramref name="parts"/> into one positions-only
		/// vertex and triangle list. With <paramref name="unindexed"/>, every triangle corner
		/// is its own vertex — a soup no edge of which pairs by index, the shape an STL import
		/// hands over — else every part keeps its own shared vertices (closed shells that may
		/// cross).
		/// </summary>
		private static (List<Vec3> Verts, List<ulong> Tris) Concat(GlKind k, Manifold[] parts, bool unindexed)
		{
			List<Vec3> verts = new List<Vec3>();
			List<ulong> tris = new List<ulong>();
			foreach (Manifold part in parts)
			{
				GlMesh mesh = k.Export(part);
				List<Vec3> pos = Positions(mesh);
				if (unindexed)
				{
					for (int i = 0; i < mesh.Access.TriVertsCount; i++)
					{
						verts.Add(pos[(int)mesh.Access.TriVert(i)]);
						tris.Add((ulong)(verts.Count - 1));
					}
				}
				else
				{
					int first = verts.Count;
					verts.AddRange(pos);
					for (int i = 0; i < mesh.Access.TriVertsCount; i++)
					{
						tris.Add((ulong)first + mesh.Access.TriVert(i));
					}
				}
			}

			return (verts, tris);
		}

		/// <summary>Paint every triangle of <paramref name="mesh"/> with <c>faceOf(unit normal, centroid)</c>.</summary>
		private static GlMesh Paint(GlMesh mesh, Func<Vec3, Vec3, ulong> faceOf)
		{
			List<Vec3> pos = Positions(mesh);
			List<ulong> faces = new List<ulong>();
			for (int t = 0; t < mesh.NumTri; t++)
			{
				Vec3[] v = TriVerts(mesh, pos, t);
				Vec3 c = (v[0] + v[1] + v[2]) / 3.0;
				faces.Add(faceOf(Normalize(TriNormal(v)), c));
			}

			mesh.SetFaceIds(faces);
			return mesh;
		}

		/// <summary>
		/// A palette whose IDs span many non-coplanar triangles, the way a MatterCAD part's
		/// colour indexes cover whole regions: left of <c>x = split</c> is colour 5, right of
		/// it colour 6, except downward faces (colour 7).
		/// </summary>
		private static Func<Vec3, Vec3, ulong> RegionPalette(double split)
		{
			return (n, c) => n.Z < -0.5 ? 7UL : c.X < split ? 5UL : 6UL;
		}

		/// <summary>
		/// Assert <paramref name="mesh"/> has a run of original <paramref name="orig"/> and
		/// every such run is a backside run (run_flags bit 0): the subtracted operand's faces
		/// are flipped.
		/// </summary>
		private static void AssertBackside(GlMesh mesh, uint orig, string what)
		{
			List<int> runs = Enumerable.Range(0, mesh.RunOriginalId.Count)
				.Where(r => mesh.RunOriginalId[r] == orig
					&& mesh.Access.RunIndex(r) != mesh.Access.RunIndex(r + 1))
				.ToList();
			if (runs.Count == 0)
			{
				Assert.Fail($"{what}: no run of original {orig}");
			}

			foreach (int r in runs)
			{
				if (!(r < mesh.RunFlags.Count && (mesh.RunFlags[r] & 1) != 0))
				{
					Assert.Fail($"{what}: run {r} of the subtracted original {orig} is not a backside run");
				}
			}
		}

		private static void SoupOperand(GlKind k, double tol)
		{
			Registry reg = new Registry();

			// Two boxes touching along one edge, as an unindexed soup: four faces
			// meet on that edge and no edge pairs by index, so only the soup-keeping
			// import accepts the mesh.
			Manifold a = Manifold.Cube(new Vec3(5.0, 5.0, 5.0), false);
			Manifold b = Manifold.Cube(new Vec3(5.0, 5.0, 5.0), false).Translate(new Vec3(5.0, 5.0, 0.0));
			(List<Vec3> verts, List<ulong> tris) = Concat(k, new[] { a, b }, true);
			GlMesh mesh = Paint(k.FromPositions(verts, tris), RegionPalette(5.0));
			if (k.Import(mesh).Status() == Error.NoError)
			{
				Assert.Fail("the operand should be non-manifold");
			}

			(Manifold soup, _) = reg.ImportMeshWith(mesh, k.ImportRobust);
			if (!soup.AsImpl().IsSoup)
			{
				Assert.Fail("the operand should import as a soup");
			}

			Manifold cylM = Manifold.Cylinder(9.0, 2.0, 2.0, 24).Translate(new Vec3(5.0, 5.0, -2.0));
			(Manifold cyl, uint cylId) = reg.Import(k, cylM, CylinderPalette);
			foreach (OpType op in new[] { OpType.Add, OpType.Subtract, OpType.Intersect })
			{
				string what = $"soup {op} cyl";
				GlMesh outMesh = reg.Check(k, soup.BooleanWithEngine(cyl, op, Auto), tol, what);
				if (op == OpType.Subtract)
				{
					AssertBackside(outMesh, cylId, what);
				}

				reg.Check(k, cyl.BooleanWithEngine(soup, op, Auto), tol, $"cyl {op} soup");
			}
		}

		private static GlMesh CrossingSlabs(GlKind k)
		{
			// Two overlapping slabs in one mesh: closed shells that cross.
			Manifold a = Manifold.Cube(new Vec3(12.0, 12.0, 2.0), false);
			Manifold b = Manifold.Cube(new Vec3(14.0, 8.0, 3.0), false)
				.Rotate(0.0, 0.0, 10.0)
				.Translate(new Vec3(7.0, 2.0, -1.0));
			(List<Vec3> verts, List<ulong> tris) = Concat(k, new[] { a, b }, false);
			return Paint(k.FromPositions(verts, tris), RegionPalette(9.0));
		}

		private static void SelfIntersectingOperand(GlKind k, double tol)
		{
			Registry reg = new Registry();

			// Two overlapping slabs in one mesh: closed shells that cross, which
			// `Auto` detects and hands to the robust engine.
			(Manifold body, uint bodyId) = reg.ImportMesh(k, CrossingSlabs(k));
			Manifold cylM = Manifold.Cylinder(9.0, 2.0, 2.0, 24).Translate(new Vec3(9.0, 6.0, -3.0));
			(Manifold cyl, uint cylId) = reg.Import(k, cylM, CylinderPalette);
			foreach (OpType op in new[] { OpType.Add, OpType.Subtract, OpType.Intersect })
			{
				string what = $"self-intersecting {op} cyl";
				GlMesh outMesh = reg.Check(k, body.BooleanWithEngine(cyl, op, Auto), tol, what);
				if (op == OpType.Subtract)
				{
					AssertBackside(outMesh, cylId, what);
				}
			}

			// A post standing on the body's top where the slabs do not overlap: the
			// floor around it keeps the body's colour.
			Manifold post = Manifold.Cylinder(4.0, 1.5, 1.5, 24).Translate(new Vec3(3.0, 3.0, 2.0));
			(post, _) = reg.Import(k, post, Solid(1));
			Manifold outM = body.BooleanWithEngine(post, OpType.Add, Auto);
			GlMesh mesh = reg.Check(k, outM, tol, "post on self-intersecting floor");
			AssertFloorFace(mesh, 2.0, (new Vec2(0.0, 0.0), new Vec2(6.0, 6.0)), tol, bodyId, 5);
		}

		/// <summary>
		/// Rebuilding a soup keeps each triangle's source face: a self-intersecting painted
		/// body rebuilt under the positive rule, and a body with one inside-out shell rebuilt
		/// under the nonzero rule, whose rewound triangles come back as a backside run of the
		/// same original.
		/// </summary>
		private static void RebuildKeepsFaces(GlKind k, double tol)
		{
			Registry reg = new Registry();
			(Manifold body, _) = reg.ImportMesh(k, CrossingSlabs(k));
			reg.Check(k, body.RebuildSolid(WindingRule.Positive), tol, "rebuilt crossing slabs");

			// A box beside an inside-out box (its triangles wound inward).
			Manifold c = Manifold.Cube(new Vec3(4.0, 4.0, 4.0), false);
			Manifold d = Manifold.Cube(new Vec3(4.0, 4.0, 4.0), false).Translate(new Vec3(8.0, 0.0, 0.0));
			(List<Vec3> verts, List<ulong> tris) = Concat(k, new[] { c, d }, false);
			int half = tris.Count / 2;
			for (int t = half; t + 3 <= tris.Count; t += 3)
			{
				(tris[t + 1], tris[t + 2]) = (tris[t + 2], tris[t + 1]);
			}

			GlMesh mesh = Paint(k.FromPositions(verts, tris), RegionPalette(6.0));
			(Manifold inverted, uint id) = reg.ImportMeshWith(mesh, k.ImportRobust);
			GlMesh outMesh = reg.Check(k, inverted.RebuildSolid(WindingRule.Nonzero), tol, "rebuilt inside-out shell");
			List<bool> flags = Enumerable.Range(0, outMesh.RunOriginalId.Count)
				.Where(r => outMesh.RunOriginalId[r] == id)
				.Select(r => r < outMesh.RunFlags.Count && (outMesh.RunFlags[r] & 1) != 0)
				.ToList();
			if (!(flags.Contains(true) && flags.Contains(false)))
			{
				Assert.Fail(
					$"the rewound shell should be a backside run beside a front run: [{string.Join(", ", flags)}]");
			}
		}

		/// <summary>One triangle of an exported mesh with its colour: (run original ID, face ID, backside).</summary>
		private sealed class Painted
		{
			public Painted(Vec3[] v, Vec3 n, (uint Orig, ulong Face, bool Back) colour, double height)
			{
				this.V = v;
				this.N = n;
				this.Colour = colour;
				this.Height = height;
			}

			public Vec3[] V { get; }

			public Vec3 N { get; }

			public (uint Orig, ulong Face, bool Back) Colour { get; }

			public double Height { get; }
		}

		private static List<Painted> PaintedOf(GlMesh mesh)
		{
			List<Vec3> pos = Positions(mesh);
			List<Painted> outP = new List<Painted>();
			for (int run = 0; run < mesh.RunOriginalId.Count; run++)
			{
				int start = (int)(mesh.Access.RunIndex(run) / 3);
				int end = (int)(mesh.Access.RunIndex(run + 1) / 3);
				bool back = run < mesh.RunFlags.Count && (mesh.RunFlags[run] & 1) != 0;
				for (int tri = start; tri < end; tri++)
				{
					Vec3[] v = TriVerts(mesh, pos, tri);
					Vec3 n = TriNormal(v);
					double longest = Math.Max(
						Math.Max(Length(v[1] - v[0]), Length(v[2] - v[1])),
						Length(v[0] - v[2]));
					double height = longest > 0.0 ? Length(n) / longest : 0.0;
					outP.Add(new Painted(v, n, (mesh.RunOriginalId[run], mesh.Access.FaceId(tri), back), height));
				}
			}

			return outP;
		}

		/// <summary>Does triangle <paramref name="t"/> (same facing as <paramref name="n"/>) cover point <paramref name="p"/>, within <paramref name="tol"/>?</summary>
		private static bool Covers(Painted t, Vec3 p, Vec3 n, double tol)
		{
			if (Length(t.N) == 0.0 || Dot(Normalize(t.N), n) < 0.999)
			{
				return false;
			}

			Vec3 tn = Normalize(t.N);
			if (Math.Abs(Dot(tn, p - t.V[0])) > tol)
			{
				return false;
			}

			return Enumerable.Range(0, 3).All(i =>
			{
				Vec3 a = t.V[i];
				Vec3 b = t.V[(i + 1) % 3];
				Vec3 e = b - a;
				return Dot(Cross(e, p - a), tn) >= -tol * Math.Max(Length(e), 1.0);
			});
		}

		/// <summary>The colours of <paramref name="mesh"/>'s triangles covering <paramref name="p"/> with facing <paramref name="n"/>.</summary>
		private static List<(uint Orig, ulong Face, bool Back)> ColoursAt(List<Painted> mesh, Vec3 p, Vec3 n, double tol)
		{
			return mesh.Where(u => Covers(u, p, n, tol)).Select(u => u.Colour).ToList();
		}

		/// <summary>
		/// Every interior sample point of every well-shaped triangle of <paramref name="a"/>
		/// must be covered in <paramref name="b"/> by a triangle of the same colour — except,
		/// for a union, where both operands' faces cover the point with the same facing:
		/// there the fast engine's choice of surviving face follows its symbolic
		/// perturbation, which differs with the face's direction and position (even within
		/// one face), while the robust engine always keeps the first operand's. Either
		/// operand's colour is then correct; <paramref name="ins"/> are the two operands' own
		/// triangles, to recognise such points.
		/// </summary>
		private static void SameColoursOneWay(
			List<Painted> a,
			List<Painted> b,
			(List<Painted> InA, List<Painted> InB)? ins,
			double tol,
			string what)
		{
			List<string> failures = new List<string>();
			for (int i = 0; i < a.Count; i++)
			{
				Painted t = a[i];
				if (t.Height <= 1000.0 * tol)
				{
					continue; // a sliver's facing is noise
				}

				Vec3 n = Normalize(t.N);
				Vec3 c = (t.V[0] + t.V[1] + t.V[2]) / 3.0;
				Vec3[] samples =
				{
					c,
					(t.V[0] + (c * 2.0)) / 3.0,
					(t.V[1] + (c * 2.0)) / 3.0,
					(t.V[2] + (c * 2.0)) / 3.0,
				};
				foreach (Vec3 p in samples)
				{
					List<(uint Orig, ulong Face, bool Back)> found = ColoursAt(b, p, n, tol);
					if (found.Contains(t.Colour))
					{
						continue;
					}

					if (ins is (List<Painted> inA, List<Painted> inB))
					{
						List<(uint Orig, ulong Face, bool Back)> ca = ColoursAt(inA, p, n, tol);
						List<(uint Orig, ulong Face, bool Back)> cb = ColoursAt(inB, p, n, tol);
						bool Either((uint Orig, ulong Face, bool Back) col) =>
							ca.Concat(cb).Any(x => x.Orig == col.Orig && x.Face == col.Face);
						if (ca.Count != 0 && cb.Count != 0 && Either(t.Colour) && found.Any(Either))
						{
							continue;
						}
					}

					failures.Add(
						$"tri {i} [{t.V[0]}, {t.V[1]}, {t.V[2]}] at {p}: colour {t.Colour}, other has [{string.Join(", ", found)}]");
				}
			}

			if (failures.Count != 0)
			{
				Assert.Fail($"{what}: {failures.Count} samples disagree:\n" + string.Join("\n", failures.Take(20)));
			}
		}

		/// <summary>
		/// The fast and robust results of one boolean paint the same surface with the same
		/// colours, up to triangulation (and, for a union, up to which operand's face survives
		/// where both coincide — see <see cref="SameColoursOneWay"/>).
		/// </summary>
		private static void EnginesAgree(GlKind k, Manifold a, Manifold b, OpType op, double tol, string what)
		{
			List<Painted> fast = PaintedOf(k.Export(a.BooleanWithEngine(b, op, EngineExact)));
			List<Painted> robust = PaintedOf(k.Export(a.BooleanWithEngine(b, op, EngineRobust)));
			if (fast.Count == 0 || robust.Count == 0)
			{
				Assert.Fail($"{what}: empty result");
			}

			List<Painted> inA = PaintedOf(k.Export(a));
			List<Painted> inB = PaintedOf(k.Export(b));
			(List<Painted>, List<Painted>)? ins = op == OpType.Add ? (inA, inB) : null;
			SameColoursOneWay(robust, fast, ins, tol, $"{what}: robust vs fast");
			SameColoursOneWay(fast, robust, ins, tol, $"{what}: fast vs robust");
		}

		private static void CrossEngine(GlKind k, double tol)
		{
			Registry reg = new Registry();
			(Manifold b, _) = reg.Import(k, Manifold.Cube(new Vec3(10.0, 10.0, 10.0), false), BoxPalette);
			Manifold cyl = Manifold.Cylinder(14.0, 3.0, 3.0, 32).Translate(new Vec3(5.0, 5.0, -2.0));
			(Manifold c, _) = reg.Import(k, cyl, CylinderPalette);
			Manifold side = c.Translate(new Vec3(4.0, 0.0, 0.0)).Rotate(0.0, 0.0, 15.0);
			foreach (OpType op in new[] { OpType.Add, OpType.Subtract, OpType.Intersect })
			{
				EnginesAgree(k, b, c, op, tol, $"box {op} cyl");
				EnginesAgree(k, c, b, op, tol, $"cyl {op} box");
				EnginesAgree(k, b, side, op, tol, $"box {op} offset cyl");
			}

			// Coplanar contacts: a box on a box, a flush notch, a post on a floor.
			(Manifold baseM, _) = reg.Import(k, Manifold.Cube(new Vec3(10.0, 10.0, 5.0), false), BoxPalette);
			Manifold top = Manifold.Cube(new Vec3(4.0, 4.0, 4.0), false).Translate(new Vec3(3.0, 3.0, 5.0));
			(top, _) = reg.Import(k, top, Solid(7));
			EnginesAgree(k, baseM, top, OpType.Add, tol, "box on box");
			Manifold over = top.Translate(new Vec3(5.0, -3.0, 0.0));
			EnginesAgree(k, baseM, over, OpType.Add, tol, "box over edge");
			Manifold cutter = Manifold.Cube(new Vec3(4.0, 10.0, 3.0), false).Translate(new Vec3(3.0, 0.0, 2.0));
			(cutter, _) = reg.Import(k, cutter, BoxPalette);
			foreach (OpType op in new[] { OpType.Subtract, OpType.Intersect, OpType.Add })
			{
				EnginesAgree(k, baseM, cutter, op, tol, $"flush notch {op}");
			}

			// Same-facing coplanar overlap: both tops at z = 5.
			(Manifold twin, _) = reg.Import(
				k,
				Manifold.Cube(new Vec3(6.0, 6.0, 5.0), false).Translate(new Vec3(5.0, 5.0, 0.0)),
				Solid(9));
			foreach (OpType op in new[] { OpType.Add, OpType.Subtract, OpType.Intersect })
			{
				EnginesAgree(k, baseM, twin, op, tol, $"shared top {op}");
				EnginesAgree(k, twin, baseM, op, tol, $"shared top reversed {op}");
			}
		}
	}
}
