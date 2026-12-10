// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts custom_designation in solidcore-ops/src/threads.rs.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class ThreadCatalogueOperations
{
    /// <summary>Formats the canonical designation of a custom thread.</summary>
    /// <param name="profile">The basic profile. A V requires an included angle in degrees.</param>
    /// <param name="majorDiameterMillimetres">The major diameter in millimetres.</param>
    /// <param name="pitchMillimetres">The pitch in millimetres.</param>
    /// <param name="designation">The canonical designation on success or null on refusal.</param>
    /// <param name="refusal">The input or geometry diagnostic on refusal or null on success.</param>
    /// <returns>Whether the profile and rounded dimensions define a custom thread.</returns>
    /// <remarks>Lengths and V angles are rounded to six decimal places for the designation.</remarks>
    public static bool TryFormatCustomDesignation(CustomThreadProfileRecord profile, double majorDiameterMillimetres,
        double pitchMillimetres, [NotNullWhen(true)] out string? designation, [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        var kernelProfile = new CustomThreadProfile((CustomThreadForm)profile.Form, profile.IncludedAngleDegrees);
        if (!CustomThread.TryCreate(kernelProfile, majorDiameterMillimetres, pitchMillimetres, out var thread, out var error))
        {
            designation = null;
            refusal = ThreadGrooveConverter.ToRecord(error);
            return false;
        }
        designation = thread.Designation;
        refusal = null;
        return true;
    }
}
