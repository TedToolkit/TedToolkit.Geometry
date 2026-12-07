// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts operation-scoped trim preparation and kept face caches in query/brep/ray.rs and ray/live.rs.

using System.Collections.Concurrent;

namespace TedToolkit.Geometry;

/// <summary>Represents reusable ray queries against one immutable B-rep snapshot.</summary>
/// <remarks>Concurrent rays share trim preparation. A face's trim data is built at most once for this
/// object, when a contact first needs it. Recovered curves belong to the query and leave the snapshot unchanged.</remarks>
public sealed class PreparedBrepRayQueries
{
    private readonly Brep _body;
    private readonly ConcurrentDictionary<BrepFaceId, Lazy<FaceUvRegion>> _regions = new();

    internal PreparedBrepRayQueries(Brep body) => _body = body;

    /// <inheritdoc cref="Brep.FindFirstFaceHit(Point3d, Vector3d)"/>
    public BrepFaceRayHit? FindFirstFaceHit(Point3d origin, Vector3d direction) =>
        _body.FindFirstFaceHit(origin, direction, this);

    /// <inheritdoc cref="Brep.FindFaceHits(Point3d, Vector3d)"/>
    public BrepFaceHit[] FindFaceHits(Point3d origin, Vector3d direction) => _body.FindFaceHits(origin, direction, this);

    internal FaceUvRegion ReadRegion(BrepFaceId face) => _regions.GetOrAdd(face,
        static (id, body) => new(() => CreateRegion(body, id)), _body).Value;

    internal BrepTrim ReadTrim(BrepFaceId face, int loop, int index, BrepTrim trim) =>
        trim.ParameterCurve is null ? ReadRegion(face).GetTrim(loop, index) : trim;

    private static FaceUvRegion CreateRegion(Brep body, BrepFaceId face)
    {
        var entity = body.GetFace(face);
        foreach (var id in entity.Loops)
        {
            var loop = body.GetLoop(id);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                if (loop.GetTrim(i).ParameterCurve is not null)
                    continue;
                if (body.CheckLoopClosure(new(face, false), id).Status != BrepLoopClosureStatus.Closed)
                    throw new ArithmeticException("A ray cannot prepare missing trims on an open face loop.");
                break;
            }
        }
        return new(body, entity, trimRecoveryTolerance: Math.Max(body.Tolerance, entity.Tolerance));
    }
}

public sealed partial class Brep
{
    /// <summary>Prepares a reusable ray query for this snapshot.</summary>
    /// <returns>The bound query. Faces prepare their trims on demand.</returns>
    public PreparedBrepRayQueries PrepareRayQueries() => new(this);
}
