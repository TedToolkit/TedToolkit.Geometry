// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts rails_wholly_past, sides_wholly_off, and carried in blend/fillet_executive/session/tangent_rollover.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const int RolloverSectionIntervals = 16;

    /// <summary>Checks whether each round contact can transfer wholly across a tangent edge by solving sections along the guide.</summary>
    /// <param name="offsets">The two guide faces and their signed offsets along the natural chart normals.</param>
    /// <param name="selection">The viable substitutions in the original support order.</param>
    /// <param name="tangencyToleranceRadians">The permitted angular change in [0, π/2].</param>
    /// <param name="tolerance">The finite positive model-space allowance for solving the contact equations.</param>
    /// <param name="cancellationToken">Cancels section tracing and offset certification.</param>
    /// <returns>True when the section probe finishes. Either substitution can be absent.</returns>
    /// <remarks>Both ends and fifteen intervening stations are solved in order. Each changed contact must
    /// be off its original trim at every station and on the candidate face after solving again. A candidate's
    /// offset must preserve both principal factors over its modeled rectangle. When both sides change,
    /// the two proposed supports must carry the new sections together. The recomputed continuous rails
    /// require their own containment and clearance checks before insertion.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID, offset, angle, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TrySelectSampledTangentRollover(BrepBlendEdgeOffsets offsets, out WholeTangentRolloverSelection selection,
        double tangencyToleranceRadians = .001, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ValidateBlendOffsetInputs(offsets);
        ValidateRailCrossingOffsets(offsets.FirstOffset, offsets.SecondOffset, tolerance);
        ValidateSectorAngle(tangencyToleranceRadians);
        cancellationToken.ThrowIfCancellationRequested();
        selection = default;
        var guide = GetEdge(offsets.Edge);
        var radial = GetRadialEdgeUses(offsets.Edge);
        if (radial.Length != 2 || offsets.FirstFace == offsets.SecondFace ||
            ReadRolloverOccurrence(offsets.FirstFace, offsets.Edge) is null ||
            ReadRolloverOccurrence(offsets.SecondFace, offsets.Edge) is null ||
            !(guide.Interval.Length > 0 && guide.Interval.IsBounded))
            return false;

        try
        {
            var first = ReadCandidates(offsets.FirstFace);
            var second = ReadCandidates(offsets.SecondFace);
            var firstOff = first.Count != 0;
            var secondOff = second.Count != 0;
            if (!(firstOff || secondOff))
                return true;
            var completed = TryVisitRolloverSections(offsets, guide, default, tangencyToleranceRadians, tolerance,
                ReadInitialContacts, cancellationToken);
            if (!completed)
                return !firstOff && !secondOff;

            var changeA = firstOff ? SelectFirstCarrying(first, offsets.FirstOffset, firstSide: true) : null;
            var changeB = secondOff ? SelectFirstCarrying(second, offsets.SecondOffset, firstSide: false) : null;
            var trial = new WholeTangentRolloverSelection(changeA, changeB);
            if (changeA is not null && changeB is not null && !Carried(trial))
                return true;
            selection = trial;
            return true;

            bool ReadInitialContacts(BrepBlendSectionContacts contacts)
            {
                firstOff = firstOff && IsOutside(contacts.First);
                secondOff = secondOff && IsOutside(contacts.Second);
                return firstOff || secondOff;
            }

            List<WholeTangentRolloverSupport> ReadCandidates(BrepFaceId face)
            {
                var choices = new List<WholeTangentRolloverSupport>();
                foreach (var edge in GetFaceEdgeIds(face))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (edge != offsets.Edge && ReadTangentRolloverDestination(face, edge, tangencyToleranceRadians) is { } next)
                        choices.Add(next);
                }
                return choices;
            }

            WholeTangentRolloverSupport? SelectFirstCarrying(List<WholeTangentRolloverSupport> choices, double distance, bool firstSide)
            {
                foreach (var next in choices)
                {
                    var face = GetFace(next.Face);
                    var signed = next.OppositeNormals ? -distance : distance;
                    var change = firstSide ? new WholeTangentRolloverSelection(next, null) : new(null, next);
                    if (face.ProceduralBlend is null && face.ProceduralSweep is null && Carried(change) &&
                        face.Surface.CertifyUnfoldedOffset(signed, cancellationToken))
                        return next;
                }
                return null;
            }

            bool Carried(WholeTangentRolloverSelection change) =>
                TryVisitRolloverSections(offsets, guide, change, tangencyToleranceRadians, tolerance,
                    contacts => (change.First is null || !IsOutside(contacts.First)) &&
                        (change.Second is null || !IsOutside(contacts.Second)), cancellationToken);

            bool IsOutside(BrepBlendSectionContact contact)
            {
                var surface = GetFace(contact.Face).Surface;
                var bounds = surface.ActiveSurfaceBounds;
                var (u, v) = SplineClosure.GetClosedAxes(surface);
                var uv = contact.Parameters;
                return ClassifyFaceUv(contact.Face, new(Wrap(uv.X, bounds.U, u), Wrap(uv.Y, bounds.V, v)), Tolerance)
                    .Location == BrepFacePointLocation.Outside;
            }
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }

        static double Wrap(double value, ParameterInterval range, bool periodic)
        {
            if (!periodic || range.Contains(value))
                return value;
            var offset = (value - range.Min) % range.Length;
            return range.Min + (offset < 0 ? offset + range.Length : offset);
        }
    }

    private bool TryVisitRolloverSections(BrepBlendEdgeOffsets offsets, BrepEdge guide, WholeTangentRolloverSelection change,
        double tangency, double tolerance, Func<BrepBlendSectionContacts, bool> visit, CancellationToken cancellationToken)
    {
        var start = guide.Curve.Evaluate(guide.Interval.Min);
        if (!TryReadTangentRolloverSupport(offsets.Edge, offsets.FirstFace, offsets.FirstOffset, change.First, start,
                tangency, out var firstFace, out var first) ||
            !TryReadTangentRolloverSupport(offsets.Edge, offsets.SecondFace, offsets.SecondOffset, change.Second, start,
                tangency, out var secondFace, out var second) ||
            firstFace == secondFace)
            return false;
        var accuracy = Math.Max(double.Epsilon, tolerance / 32);
        for (var i = 0; i <= RolloverSectionIntervals; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var t = guide.Interval.Evaluate((double)i / RolloverSectionIntervals);
            var jet = guide.Curve.EvaluateJet(t, i == RolloverSectionIntervals ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!ExactRoundBuilder.TrySolveSpineStation(first, second, jet, accuracy, includeAcceleration: false,
                    out var sample, out _, out _, out _) ||
                !visit(new(sample.Center, new(firstFace, sample.FirstParameters, sample.FirstContact),
                    new(secondFace, sample.SecondParameters, sample.SecondContact))))
                return false;
            first = first with { Seed = KeepSpineSeedNear(first.AnalyticExtension, sample.FirstParameters, first.Seed) };
            second = second with { Seed = KeepSpineSeedNear(second.AnalyticExtension, sample.SecondParameters, second.Seed) };
        }
        return true;
    }
}
