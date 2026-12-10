// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/offset.rs::shell for immutable portable records.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Constructs a hollow wall from a portable solid.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="thickness">The signed normal distance in model units, negative for inward walls.</param>
    /// <param name="openFaces">Distinct face IDs in the source record that admit openings.</param>
    /// <param name="tolerance">The positive model-space tolerance, or the body tolerance when positive.</param>
    /// <param name="cancellationToken">Cancels clearance, plane intersections and boundary assembly.</param>
    /// <returns>The new wall as a portable record.</returns>
    /// <seealso cref="Brep.Shell"/>
    public static BrepRecord Shell(BrepRecord body, double thickness, ReadOnlySpan<BrepFaceId> openFaces = default,
        double? tolerance = null, CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(body).Shell(thickness, openFaces, tolerance, cancellationToken));

    /// <summary>Constructs a hollow wall and reports the source faces and edges of its boundary.</summary>
    /// <inheritdoc cref="Shell(BrepRecord, double, ReadOnlySpan{BrepFaceId}, double?, CancellationToken)" path="/param"/>
    /// <returns>The wall and its history relative to the input record.</returns>
    /// <remarks>Supports convex planar shells, whole spheres, spherical caps, closed ring tori with one analytic support,
    /// capped circular cylinders and frusta, inward walls at tangent spherical or stadium openings,
    /// inward shells of polygonal prisms with circular bores, closed inward shells with planar or conic footprint branches,
    /// and inward shells opened at the cap of a cylindrical boss with a concave circular root round on a cylindrical base.
    /// A closed box with twelve equal rounds retains the spherical corner centers and the source edge clocks where both skins remain rounded.
    /// Offset copies are generated faces. An opening rim inherits the role of the cell that supplies it.
    /// A flat bridge at the base of a split spherical opening is generated along the original equatorial edge.
    /// The cylindrical bridge of a rounded capsule is generated along the original sole rim.
    /// An inward shell of a rectangular solid with an isolated round beside its open top generates
    /// the planar bridge along the original tangent rail.
    /// An inward shell opened at both quarters of a split round end keeps the curved strips as
    /// source faces and traces the inset caps to their coplanar support groups.
    /// An opening beside four equal mitred bottom rounds traces each generated step wall to its original rim edge.
    /// A collar that remains when the wall consumes all four rounds keeps its original face and rim sources.
    /// The inset of a rectangular bar swept along two straight legs and a tangent quarter circle
    /// traces each wall to its corresponding source wall and the opening rim to the original cap edges.
    /// A drain-pocket shell records the two rims as a split of the stationary top face. New edges formed by
    /// offset supports that met only at a source vertex have no input edge origin.</remarks>
    /// <exception cref="NotSupportedException">The shell construction cannot report exact correspondence for the supplied geometry.</exception>
    public static BrepHistoryResult ShellWithHistory(BrepRecord body, double thickness, ReadOnlySpan<BrepFaceId> openFaces = default,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        var (wall, faceSources, edgeSources, facesAlongEdges) =
            BrepConverter.ToKernel(body).ShellWithLineage(thickness, openFaces, tolerance, cancellationToken);
        var retained = faceSources.SelectMany(origins => origins).Where(origin => !origin.Offset).ToLookup(origin => origin.Source);
        ImmutableArray<BrepFaceHistory> faces = [..faceSources.Select((origins, index) =>
        {
            if (facesAlongEdges?[index] is int edge)
                return new BrepFaceHistory([BrepHistoryFaceOrigin.Edge(0, edge)], BrepHistoryChange.Generated);
            return new BrepFaceHistory(
                [..origins.Select(origin => origin.Offset ? BrepHistoryFaceOrigin.Offset(0, origin.Source) : BrepHistoryFaceOrigin.Face(0, origin.Source))],
                origins.Length switch
                {
                    0 => BrepHistoryChange.Generated,
                    _ when origins.All(origin => origin.Offset) => BrepHistoryChange.Generated,
                    > 1 => BrepHistoryChange.Merged,
                    _ when retained[origins[0].Source].Count() > 1 => BrepHistoryChange.Split,
                    _ => BrepHistoryChange.Kept,
                });
        })];
        var record = BrepConverter.ToRecordWithRadialUses(wall);
        return new(record, BuildSingleOperandHistory(record, faces, edgeSources));
    }
}
