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

// Provenance.cs — port of robust/provenance.rs, whose header reads:
//
//   Which input face each robust-engine output triangle lies on, in the fast
//   engine's terms (`TriRef` + `Relation`).
//
//   Every output triangle of the robust pipeline is a piece of one input
//   triangle (robust/graph_types.rs `Piece::mesh`/`Piece::tri`): the
//   intersection graph splits input triangles, each arrangement sub-triangle
//   keeps its parent's index, cell extraction keeps the representative piece's
//   index for a coincident stack, and assembly (robust/assemble.rs) hands the
//   resulting per-triangle `TriRef`s to the import, so simplification merges
//   only triangles of one source face (`TriRef::same_face`) and the export
//   writes each triangle's run original ID, face ID, run transform and run
//   flags exactly as it does for a fast-engine result.
//
//   The mesh IDs follow the fast engine's `update_reference`
//   (boolean_result_assemble.rs): operand P keeps its mesh IDs, operand Q's are
//   shifted past a freshly reserved block, and a subtracted Q's relations are
//   marked backside. The robust engine winds its output from the cell labels
//   rather than from the input faces, so a triangle can also come out reversed
//   where the fast engine has no counterpart (an inside-out region kept under
//   the nonzero rule, or a mis-wound shell rebuilt): such a triangle moves to a
//   sibling mesh ID whose relation differs only in its backside flag, so the
//   export still tells a consumer exactly which triangles are flipped.
//
// The Rust's `BTreeMap`/`BTreeSet` are `SortedDictionary`/`SortedSet` here: the
// relations and the backside bases are iterated, and their ascending order decides
// which mesh IDs the reserved blocks hand out. The `local` and `sibling` maps are
// probe-only (never iterated), so plain `Dictionary` serves them.

namespace ManifoldSharp.Robust
{
	/// <summary>Output-ready provenance of every input triangle, per operand slot.</summary>
	public sealed class RefCtx
	{
		private RefCtx(List<TriRef>[] triRef, SortedDictionary<int, Relation> relations, bool[] expectFlip)
		{
			this.TriRefs = triRef;
			this.Relations = relations;
			this.ExpectFlip = expectFlip;
		}

		/// <summary>
		/// <c>TriRefs[m][t]</c> (the Rust's <c>tri_ref</c>; plural here so the name does not
		/// shadow the <see cref="ManifoldSharp.TriRef"/> type inside this class): the <see cref="ManifoldSharp.TriRef"/> an output triangle lying
		/// on triangle <c>t</c> of operand <c>m</c> carries, its mesh ID already moved into the
		/// output's ID space.
		/// </summary>
		public List<TriRef>[] TriRefs { get; }

		/// <summary>The output's relation per mesh ID (before backside siblings).</summary>
		public SortedDictionary<int, Relation> Relations { get; }

		/// <summary>
		/// Whether an operand's triangles are expected to come out reversed (a subtracted
		/// Q), which its relations already record as backside.
		/// </summary>
		public bool[] ExpectFlip { get; }

		/// <summary>
		/// Provenance for a two-operand boolean; <paramref name="invertB"/> for a
		/// subtraction, whose second operand's faces come out reversed.
		/// </summary>
		/// <param name="a">Operand P.</param>
		/// <param name="b">Operand Q.</param>
		/// <param name="invertB">Whether Q is subtracted.</param>
		/// <returns>The provenance context.</returns>
		public static RefCtx ForOperands(ManifoldImpl a, ManifoldImpl b, bool invertB)
		{
			ArgumentNullException.ThrowIfNull(a);
			ArgumentNullException.ThrowIfNull(b);
			(List<TriRef> refA, SortedDictionary<int, Relation> relations) = OperandRefs(a);
			(List<TriRef> refB, SortedDictionary<int, Relation> relB) = OperandRefs(b);
			int offset = (int)ManifoldImpl.ReserveIds((uint)relB.Count);
			for (int i = 0; i < refB.Count; i++)
			{
				TriRef r = refB[i];
				r.MeshId += offset;
				refB[i] = r;
			}

			foreach (KeyValuePair<int, Relation> entry in relB)
			{
				Relation rel = entry.Value;
				rel.BackSide ^= invertB;
				relations[entry.Key + offset] = rel;
			}

			return new RefCtx(new[] { refA, refB }, relations, new[] { false, invertB });
		}

		/// <summary>
		/// Provenance for the single-operand rebuild: the operand in slot 0, slot 1 empty.
		/// </summary>
		/// <param name="a">The operand.</param>
		/// <returns>The provenance context.</returns>
		public static RefCtx ForSingle(ManifoldImpl a)
		{
			ArgumentNullException.ThrowIfNull(a);
			(List<TriRef> refA, SortedDictionary<int, Relation> relations) = OperandRefs(a);
			return new RefCtx(new[] { refA, new List<TriRef>() }, relations, new[] { false, false });
		}

		/// <summary>
		/// Provenance for concatenating <paramref name="meshes"/> into slot 0 in order (the
		/// soup branch of <see cref="Boolean3Functions.ComposeMeshes"/>).
		/// </summary>
		/// <remarks>
		/// Like the strict branch there, each input's mesh IDs become local IDs 1, 2, 3, … in
		/// input order and its coplanar groups are offset by the triangles before it; the
		/// caller then hands out fresh IDs with <see cref="ManifoldImpl.IncrementMeshIds"/>.
		/// </remarks>
		/// <param name="meshes">The inputs, in order.</param>
		/// <returns>The provenance context.</returns>
		public static RefCtx ForCompose(IReadOnlyList<ManifoldImpl> meshes)
		{
			ArgumentNullException.ThrowIfNull(meshes);
			List<TriRef> triRef = new List<TriRef>();
			SortedDictionary<int, Relation> relations = new SortedDictionary<int, Relation>();
			int nextLocal = 1;
			int triOffset = 0;
			foreach (ManifoldImpl mesh in meshes)
			{
				(List<TriRef> refs, SortedDictionary<int, Relation> rels) = OperandRefs(mesh);

				// Probe-only: looked up per triangle, never iterated.
				Dictionary<int, int> local = new Dictionary<int, int>();
				foreach (KeyValuePair<int, Relation> entry in rels)
				{
					local[entry.Key] = nextLocal;
					relations[nextLocal] = entry.Value;
					nextLocal++;
				}

				foreach (TriRef r in refs)
				{
					TriRef moved = r;
					moved.MeshId = local.TryGetValue(r.MeshId, out int id) ? id : r.MeshId;
					moved.CoplanarId = r.CoplanarId + triOffset;
					triRef.Add(moved);
				}

				triOffset += mesh.NumTri();
			}

			return new RefCtx(new[] { triRef, new List<TriRef>() }, relations, new[] { false, false });
		}

		/// <summary>
		/// The <see cref="ManifoldSharp.TriRef"/> of each output piece (in order) and the
		/// output's relations.
		/// </summary>
		/// <remarks>
		/// A piece whose winding against its source triangle differs from its operand's
		/// expectation goes to a backside sibling of its mesh ID; siblings are reserved in
		/// ascending base-ID order, so the result does not depend on piece order beyond which
		/// IDs are needed.
		/// </remarks>
		/// <param name="pieces">The selected output pieces, in output order.</param>
		/// <returns>One reference per piece, and the relations they name.</returns>
		public (List<TriRef> TriRef, SortedDictionary<int, Relation> Relations) OutputRefs(
			IReadOnlyList<Piece> pieces)
		{
			ArgumentNullException.ThrowIfNull(pieces);
			SortedSet<int> bases = new SortedSet<int>();
			foreach (Piece p in pieces)
			{
				if (this.Deviates(p))
				{
					bases.Add(this.Source(p).MeshId);
				}
			}

			SortedDictionary<int, Relation> relations = new SortedDictionary<int, Relation>(this.Relations);

			// Probe-only: looked up per deviating piece, never iterated.
			Dictionary<int, int> sibling = new Dictionary<int, int>();
			if (bases.Count != 0)
			{
				int id = (int)ManifoldImpl.ReserveIds((uint)bases.Count);
				foreach (int baseId in bases)
				{
					Relation rel = relations.TryGetValue(baseId, out Relation found) ? found : new Relation();
					rel.BackSide = !rel.BackSide;
					relations[id] = rel;
					sibling[baseId] = id;
					id++;
				}
			}

			List<TriRef> refs = new List<TriRef>(pieces.Count);
			foreach (Piece p in pieces)
			{
				TriRef r = this.Source(p);
				if (this.Deviates(p))
				{
					r.MeshId = sibling[r.MeshId];
				}

				refs.Add(r);
			}

			return (refs, relations);
		}

		/// <summary>
		/// An operand's triangle references and relations.
		/// </summary>
		/// <remarks>
		/// An impl built without references (none of the library's constructors or imports
		/// do that, but a hand-built impl can) gets one fresh mesh ID covering every
		/// triangle, with each triangle its own coplanar group — what the import gives a
		/// mesh with no runs.
		/// </remarks>
		/// <param name="imp">The operand.</param>
		/// <returns>Copies of its references and relations.</returns>
		private static (List<TriRef> Refs, SortedDictionary<int, Relation> Relations) OperandRefs(
			ManifoldImpl imp)
		{
			if (imp.MeshRelation.TriRef.Count == imp.NumTri())
			{
				return (
					new List<TriRef>(imp.MeshRelation.TriRef),
					new SortedDictionary<int, Relation>(imp.MeshRelation.MeshIdTransform));
			}

			int id = (int)ManifoldImpl.ReserveIds(1);
			List<TriRef> refs = new List<TriRef>(imp.NumTri());
			for (int t = 0; t < imp.NumTri(); t++)
			{
				refs.Add(new TriRef(id, id, -1, t));
			}

			Relation rel = new Relation();
			rel.OriginalId = id;
			SortedDictionary<int, Relation> relations = new SortedDictionary<int, Relation>();
			relations[id] = rel;
			return (refs, relations);
		}

		private bool Deviates(Piece p)
		{
			return p.Flipped != this.ExpectFlip[p.Mesh];
		}

		private TriRef Source(Piece p)
		{
			return this.TriRefs[p.Mesh][p.Tri];
		}
	}
}
