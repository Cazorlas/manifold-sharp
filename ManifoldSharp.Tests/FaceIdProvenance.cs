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

// FaceIdProvenance.cs — port of src/manifold_tests/face_id_provenance.rs (the
// shared harness; it holds no tests of its own), whose header reads:
//
//   Face-ID provenance harness: imports operands as originals whose triangles
//   carry palette-style face IDs (many triangles per ID, IDs spanning
//   non-coplanar triangles), records every input triangle per original ID, and
//   checks the provenance invariant on boolean results: each output triangle's
//   (run original ID, face ID) names an input triangle whose plane contains the
//   output triangle with the same orientation. The cases live in
//   `face_id_provenance_cases.rs` and `face_id_provenance_nested.rs`; this file
//   is shared by both and works for both the f64 `MeshGL64` and f32 `MeshGL`
//   import/export paths.
//
// The Rust's `GlKind` trait is generic over the MeshGL instantiation. C# has no such
// generic (see the MeshGL.cs header), so `GlKind` here is an abstract class whose two
// instances export to a `GlMesh` — the concrete MeshGL or MeshGL64 plus the library's
// own IMeshGLAccess adapter, which reads both through one surface with the same
// widening the Rust's `to_f64`/`to_u64` perform.

using ManifoldSharp;
using ManifoldSharp.Linalg;

using TUnit.Assertions;

using static ManifoldSharp.Linalg.LinalgFunctions;

namespace ManifoldSharp.Tests
{
	/// <summary>An exported mesh of either precision, read through IMeshGLAccess.</summary>
	internal sealed class GlMesh
	{
		public GlMesh(MeshGL mesh)
		{
			this.Mesh32 = mesh;
			this.Access = new MeshGLAccess(mesh);
		}

		public GlMesh(MeshGL64 mesh)
		{
			this.Mesh64 = mesh;
			this.Access = new MeshGL64Access(mesh);
		}

		public MeshGL? Mesh32 { get; }

		public MeshGL64? Mesh64 { get; }

		public IMeshGLAccess Access { get; }

		public List<uint> RunOriginalId => this.Access.RunOriginalId;

		public List<byte> RunFlags => this.Access.RunFlags;

		public int NumTri => this.Access.TriVertsCount / 3;

		/// <summary>Rust <c>mesh.face_id = ...</c>, narrowing as <c>I::from_usize</c> does.</summary>
		/// <param name="faces">One face ID per triangle.</param>
		public void SetFaceIds(IEnumerable<ulong> faces)
		{
			if (this.Mesh64 != null)
			{
				this.Mesh64.FaceId = faces.ToList();
			}
			else
			{
				// NARROWING AUDIT: the palettes produce IDs below 8, so the u32 cast is exact.
				this.Mesh32!.FaceId = faces.Select(f => (uint)f).ToList();
			}
		}

		/// <summary>Clear the run table and tangents and set one original ID.</summary>
		/// <param name="id">The reserved original ID.</param>
		public void ResetRuns(uint id)
		{
			if (this.Mesh64 != null)
			{
				this.Mesh64.RunIndex.Clear();
				this.Mesh64.RunTransform.Clear();
				this.Mesh64.RunFlags.Clear();
				this.Mesh64.HalfedgeTangent.Clear();
				this.Mesh64.RunOriginalId = new List<uint> { id };
			}
			else
			{
				this.Mesh32!.RunIndex.Clear();
				this.Mesh32.RunTransform.Clear();
				this.Mesh32.RunFlags.Clear();
				this.Mesh32.HalfedgeTangent.Clear();
				this.Mesh32.RunOriginalId = new List<uint> { id };
			}
		}
	}

	/// <summary>One MeshGL instantiation: how to export a Manifold to it and import it back.</summary>
	internal abstract class GlKind
	{
		public static readonly GlKind Gl64 = new Gl64Kind();

		public static readonly GlKind Gl32 = new Gl32Kind();

		public abstract GlMesh Export(Manifold m);

		public abstract Manifold Import(GlMesh mesh);

		/// <summary>The import that keeps a non-manifold (but closed) mesh as a soup.</summary>
		/// <param name="mesh">The mesh.</param>
		/// <returns>The imported manifold.</returns>
		public abstract Manifold ImportRobust(GlMesh mesh);

		/// <summary>
		/// A positions-only mesh of this kind (<c>num_prop</c> 3), each coordinate and index
		/// converted as the Rust's <c>P::from_f64</c> / <c>I::from_usize</c> do.
		/// </summary>
		/// <param name="verts">The vertex positions.</param>
		/// <param name="triVerts">Three vertex indices per triangle.</param>
		/// <returns>The mesh.</returns>
		public abstract GlMesh FromPositions(List<Vec3> verts, List<ulong> triVerts);

		private sealed class Gl64Kind : GlKind
		{
			public override GlMesh Export(Manifold m) => new GlMesh(m.GetMeshGL64(-1));

			public override Manifold Import(GlMesh mesh) => Manifold.FromMeshGL64(mesh.Mesh64!);

			public override Manifold ImportRobust(GlMesh mesh) => Manifold.FromMeshGL64Robust(mesh.Mesh64!);

			public override GlMesh FromPositions(List<Vec3> verts, List<ulong> triVerts)
			{
				MeshGL64 mesh = new MeshGL64();
				mesh.NumProp = 3;
				foreach (Vec3 p in verts)
				{
					mesh.VertProperties.Add(p.X);
					mesh.VertProperties.Add(p.Y);
					mesh.VertProperties.Add(p.Z);
				}

				mesh.TriVerts = new List<ulong>(triVerts);
				return new GlMesh(mesh);
			}
		}

		private sealed class Gl32Kind : GlKind
		{
			public override GlMesh Export(Manifold m) => new GlMesh(m.GetMeshGL(-1));

			public override Manifold Import(GlMesh mesh) => Manifold.FromMeshGL(mesh.Mesh32!);

			public override Manifold ImportRobust(GlMesh mesh) => Manifold.FromMeshGLRobust(mesh.Mesh32!);

			public override GlMesh FromPositions(List<Vec3> verts, List<ulong> triVerts)
			{
				MeshGL mesh = new MeshGL();
				mesh.NumProp = 3;
				foreach (Vec3 p in verts)
				{
					mesh.VertProperties.Add((float)p.X);
					mesh.VertProperties.Add((float)p.Y);
					mesh.VertProperties.Add((float)p.Z);
				}

				// NARROWING AUDIT: the test meshes hold a few hundred vertices.
				mesh.TriVerts = triVerts.Select(t => (uint)t).ToList();
				return new GlMesh(mesh);
			}
		}
	}

	/// <summary>
	/// Every registered input mesh, keyed by the original ID it was imported with, and the
	/// provenance invariant over boolean results.
	/// </summary>
	internal sealed class Registry
	{
		public const BooleanEngine EngineExact = BooleanEngine.Exact;

		public const BooleanEngine EngineRobust = BooleanEngine.Robust;

		private readonly SortedDictionary<uint, List<(ulong Face, Vec3[] V)>> sources
			= new SortedDictionary<uint, List<(ulong Face, Vec3[] V)>>();

		public static Vec3 TriNormal(Vec3[] v)
		{
			return Cross(v[1] - v[0], v[2] - v[0]);
		}

		public static List<Vec3> Positions(GlMesh mesh)
		{
			IMeshGLAccess a = mesh.Access;
			int np = (int)a.NumPropRaw;
			List<Vec3> pos = new List<Vec3>();
			for (int i = 0; i < a.VertPropertiesCount / np; i++)
			{
				pos.Add(new Vec3(
					a.VertProperty(np * i),
					a.VertProperty((np * i) + 1),
					a.VertProperty((np * i) + 2)));
			}

			return pos;
		}

		public static Vec3[] TriVerts(GlMesh mesh, List<Vec3> pos, int tri)
		{
			Vec3 At(int j) => pos[(int)mesh.Access.TriVert((3 * tri) + j)];
			return new[] { At(0), At(1), At(2) };
		}

		/// <summary>Box palette: top and bottom share 0, the X sides 1, the Y sides 2.</summary>
		public static ulong BoxPalette(Vec3 n, Vec3 c)
		{
			if (Math.Abs(n.Z) > 0.5)
			{
				return 0;
			}

			return Math.Abs(n.X) > 0.5 ? 1UL : 2UL;
		}

		/// <summary>Cylinder palette: the curved side and the top share 0, the bottom is 1.</summary>
		public static ulong CylinderPalette(Vec3 n, Vec3 c)
		{
			return n.Z < -0.5 ? 1UL : 0UL;
		}

		/// <summary>One colour for the whole mesh.</summary>
		public static Func<Vec3, Vec3, ulong> Solid(ulong face)
		{
			return (_, _) => face;
		}

		/// <summary>
		/// Assert every exported triangle lying on the plane <c>z = height</c> facing +Z with
		/// its centroid inside the XY rectangle <paramref name="region"/> carries
		/// <paramref name="face"/> from original <paramref name="orig"/>, and that at least one
		/// does.
		/// </summary>
		public static void AssertFloorFace(
			GlMesh mesh,
			double height,
			(Vec2 Lo, Vec2 Hi) region,
			double tol,
			uint orig,
			ulong face)
		{
			List<Vec3> pos = Positions(mesh);
			int found = 0;
			for (int run = 0; run < mesh.RunOriginalId.Count; run++)
			{
				int start = (int)(mesh.Access.RunIndex(run) / 3);
				int end = (int)(mesh.Access.RunIndex(run + 1) / 3);
				for (int tri = start; tri < end; tri++)
				{
					Vec3[] v = TriVerts(mesh, pos, tri);
					Vec3 n = TriNormal(v);
					if (Length(n) == 0.0 || Normalize(n).Z < 0.999)
					{
						continue;
					}

					if (!v.All(p => Math.Abs(p.Z - height) <= tol))
					{
						continue;
					}

					Vec3 c = (v[0] + v[1] + v[2]) / 3.0;
					if (c.X < region.Lo.X || c.Y < region.Lo.Y || c.X > region.Hi.X || c.Y > region.Hi.Y)
					{
						continue;
					}

					found++;
					(uint, ulong) got = (mesh.RunOriginalId[run], mesh.Access.FaceId(tri));
					if (got != (orig, face))
					{
						Assert.Fail($"floor triangle {tri} {v[0]} {v[1]} {v[2]} carries the wrong colour: {got} != {(orig, face)}");
					}
				}
			}

			if (found == 0)
			{
				Assert.Fail($"no triangle lies on the floor z = {height}");
			}
		}

		/// <summary>
		/// Export <paramref name="m"/>, colour each triangle with
		/// <c>faceOf(unit normal, centroid)</c>, and import it back as a fresh original with
		/// those face IDs: the import path a consumer uses (MeshGL with <c>FaceId</c> set and
		/// one reserved <c>RunOriginalId</c>).
		/// </summary>
		public (Manifold M, uint Id) Import(GlKind k, Manifold m, Func<Vec3, Vec3, ulong> faceOf)
		{
			GlMesh mesh = k.Export(m);
			List<Vec3> pos = Positions(mesh);
			int n = mesh.NumTri;
			List<ulong> faces = new List<ulong>(n);
			for (int t = 0; t < n; t++)
			{
				Vec3[] v = TriVerts(mesh, pos, t);
				Vec3 c = (v[0] + v[1] + v[2]) / 3.0;
				faces.Add(faceOf(Normalize(TriNormal(v)), c));
			}

			mesh.SetFaceIds(faces);
			return this.ImportMesh(k, mesh);
		}

		/// <summary>
		/// Import <paramref name="mesh"/> (whose face IDs are already set, e.g. the colours a
		/// previous boolean recovered) as a fresh original, dropping its runs.
		/// </summary>
		public (Manifold M, uint Id) ImportMesh(GlKind k, GlMesh mesh)
		{
			return this.ImportMeshWith(mesh, k.Import);
		}

		/// <summary><see cref="ImportMesh"/> through <paramref name="import"/>.</summary>
		public (Manifold M, uint Id) ImportMeshWith(GlMesh mesh, Func<GlMesh, Manifold> import)
		{
			uint id = Manifold.ReserveIds(1);
			mesh.ResetRuns(id);
			List<Vec3> pos = Positions(mesh);
			List<(ulong Face, Vec3[] V)> planes = new List<(ulong Face, Vec3[] V)>();
			for (int t = 0; t < mesh.NumTri; t++)
			{
				Vec3[] v = TriVerts(mesh, pos, t);
				ulong face = mesh.Access.FaceId(t);
				Vec3 n = TriNormal(v);
				if (Length(n) == 0.0)
				{
					continue;
				}

				Vec3 nu = Normalize(n);
				bool dup = planes.Any(p =>
				{
					Vec3 pn = Normalize(TriNormal(p.V));
					return p.Face == face && Dot(pn, nu) > 1.0 - 1e-12 && Math.Abs(Dot(pn, v[0] - p.V[0])) < 1e-9;
				});
				if (!dup)
				{
					planes.Add((face, v));
				}
			}

			this.sources[id] = planes;
			Manifold outM = import(mesh);
			if (outM.Status() != Error.NoError)
			{
				Assert.Fail($"import failed: {outM.Status()}");
			}

			return (outM, id);
		}

		/// <summary>
		/// Check the provenance invariant on <paramref name="m"/>'s exported mesh; returns it
		/// so a caller can re-import it.
		/// </summary>
		public GlMesh Check(GlKind k, Manifold m, double tol, string what)
		{
			if (m.Status() != Error.NoError)
			{
				Assert.Fail($"{what}: boolean failed");
			}

			if (m.NumTri() <= 0)
			{
				Assert.Fail($"{what}: empty result");
			}

			GlMesh mesh = k.Export(m);
			IMeshGLAccess a = mesh.Access;
			List<Vec3> pos = Positions(mesh);
			int numRun = mesh.RunOriginalId.Count;
			List<string> failures = new List<string>();
			for (int run = 0; run < numRun; run++)
			{
				uint orig = mesh.RunOriginalId[run];
				int start = (int)(a.RunIndex(run) / 3);
				int end = (int)(a.RunIndex(run + 1) / 3);
				if (start == end)
				{
					continue;
				}

				if (!this.sources.TryGetValue(orig, out List<(ulong Face, Vec3[] V)>? planes))
				{
					failures.Add($"run {run}: original id {orig} was never registered");
					continue;
				}

				int r = run;
				Vec3 Xf(Vec3 p)
				{
					if (a.RunTransformCount < 12 * (r + 1))
					{
						return p;
					}

					double M(int kk) => a.RunTransform((12 * r) + kk);
					return new Vec3(
						(M(0) * p.X) + (M(3) * p.Y) + (M(6) * p.Z) + M(9),
						(M(1) * p.X) + (M(4) * p.Y) + (M(7) * p.Z) + M(10),
						(M(2) * p.X) + (M(5) * p.Y) + (M(8) * p.Z) + M(11));
				}

				bool backside = run < mesh.RunFlags.Count && (mesh.RunFlags[run] & 1) != 0;

				// Source planes in world space, oriented as the run's triangles must be.
				List<(ulong F, Vec3 Wn, Vec3 W0)> world = planes.Select(p =>
				{
					Vec3[] w = { Xf(p.V[0]), Xf(p.V[1]), Xf(p.V[2]) };
					Vec3 n = Normalize(TriNormal(w));
					return (p.Face, backside ? -n : n, w[0]);
				}).ToList();
				for (int tri = start; tri < end; tri++)
				{
					ulong face = a.FaceId(tri);
					Vec3[] v = TriVerts(mesh, pos, tri);
					Vec3 n = TriNormal(v);
					double longest = Math.Max(
						Math.Max(Length(v[1] - v[0]), Length(v[2] - v[1])),
						Length(v[0] - v[2]));

					// Height over the longest edge: a sliver's normal is noise.
					double height = longest > 0.0 ? Length(n) / longest : 0.0;
					bool ok = world.Any(wp =>
					{
						if (wp.F != face || !v.All(p => Math.Abs(Dot(wp.Wn, p - wp.W0)) <= tol))
						{
							return false;
						}

						if (Length(n) == 0.0)
						{
							return true;
						}

						double d = Dot(Normalize(n), wp.Wn);
						return height > 100.0 * tol ? d > 0.999 : d > 0.0;
					});
					if (!ok)
					{
						failures.Add(
							$"tri {tri} (run {run}, original {orig}, face {face}): {v[0]} {v[1]} {v[2]} lies on no plane of that face");
					}
				}
			}

			if (failures.Count != 0)
			{
				Assert.Fail(
					$"{what}: {failures.Count} of {mesh.NumTri} triangles break provenance:\n"
					+ string.Join("\n", failures.Take(20)));
			}

			return mesh;
		}
	}
}
