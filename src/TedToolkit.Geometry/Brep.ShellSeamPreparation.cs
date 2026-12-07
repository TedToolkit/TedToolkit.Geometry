// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic band working-copy turns and restoration in solidcore/src/offset/shell_seams.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal readonly record struct ShellSeamTurn(BrepFaceId Source, IBrepFaceLabel WorkingSupport, Vector3d OriginalDirection);
    internal sealed record ShellSeamPreparation(Brep Body, ShellSeamTurn[] Turns, BrepFaceId[] FailedFaces);

    internal ShellSeamPreparation PrepareAnalyticBandShellSeams(ReadOnlySpan<BrepFaceId> openings, bool includeRimFeatures,
        CancellationToken cancellationToken) =>
        PrepareShellSeams(openings, toroidal: false, includeRimFeatures, shellDistance: 0, cancellationToken);

    internal ShellSeamPreparation PrepareToroidalShellSeams(ReadOnlySpan<BrepFaceId> openings, double shellDistance,
        CancellationToken cancellationToken) =>
        PrepareShellSeams(openings, toroidal: true, includeRimFeatures: true, shellDistance, cancellationToken);

    private ShellSeamPreparation PrepareShellSeams(ReadOnlySpan<BrepFaceId> openings, bool toroidal, bool includeRimFeatures,
        double shellDistance,
        CancellationToken cancellationToken)
    {
        var working = this;
        var turns = new List<ShellSeamTurn>();
        var refused = new List<BrepFaceId>();
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            var face = working.GetFace(id);
            if (openings.Contains(id) || (face.SurfaceLabel is TorusFaceLabel) != toroidal ||
                !TryReadShellBandSeamDirection(face, out var original))
                continue;
            var choice = working.GetShellSeamPlacement(id, includeRimFeatures, shellDistance, cancellationToken);
            if (choice.Direction is not { } radial)
                continue;
            if (!working.TryMoveShellBandSeam(id, radial, out var edited, cancellationToken) ||
                edited.Faces.Length != _faces.Length || edited.GetFace(id).SurfaceLabel is not { } support)
            {
                refused.Add(id);
                continue;
            }
            turns.Add(new(id, support, original));
            working = edited;
        }
        return new(working, [.. turns], [.. refused]);
    }

    internal (Brep Body, BrepFaceId[] FailedFaces) RestoreAnalyticBandShellSeams(ReadOnlySpan<ShellSeamTurn> turns,
        CancellationToken cancellationToken)
    {
        var working = this;
        var refused = new List<BrepFaceId>();
        foreach (var turn in turns)
        {
            cancellationToken.ThrowIfCancellationRequested();
            BrepFaceId? match = null;
            var ambiguous = false;
            for (var i = 0; i < working.Faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepFaceId(i);
                if (!Equals(working.GetFace(id).SurfaceLabel, turn.WorkingSupport) ||
                    !TryReadShellBandSeamDirection(working.GetFace(id), out _))
                    continue;
                if (match is not null)
                {
                    ambiguous = true;
                    break;
                }
                match = id;
            }
            if (ambiguous)
            {
                refused.Add(turn.Source);
                continue;
            }
            if (match is not { } retained)
                continue;
            if (working.TryMoveShellBandSeam(retained, turn.OriginalDirection, out var edited, cancellationToken))
                working = edited;
            else
                refused.Add(turn.Source);
        }
        return (working, [.. refused]);
    }

    private static bool TryReadShellBandSeamDirection(BrepFace face, out Vector3d direction)
    {
        direction = default;
        if (face.SurfaceLabel is TorusFaceLabel torus)
            return TryReadTorusShellSeamDirection(face, torus, out direction);
        var frame = face.SurfaceLabel switch
        {
            CylinderFaceLabel cylinder => (Frame3d?)cylinder.Frame,
            ConeFaceLabel cone => cone.Frame,
            _ => null,
        };
        return frame is { } support && TryReadBandSeamDirection(face, support, out direction);
    }

    private bool TryMoveShellBandSeam(BrepFaceId id, Vector3d direction, out Brep result, CancellationToken cancellationToken) =>
        GetFace(id).SurfaceLabel switch
        {
            TorusFaceLabel => TryMoveToroidalBandSeam(id, direction, out result, cancellationToken),
            ConeFaceLabel { HalfAngleRadians: not 0 } => TryMoveConicalBandSeam(id, direction, out result, cancellationToken),
            _ => TryMoveCylindricalBandSeam(id, direction, out result, cancellationToken),
        };
}
