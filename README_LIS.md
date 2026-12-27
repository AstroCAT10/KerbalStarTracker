# KST Phase 5 — lost-in-space star identification and attitude estimation

This MATLAB prototype is compatible with the earlier star detector and full-sky
catalog builder. It does NOT consult game orientation or calibration manifest
during recognition. It estimates camera attitude in the same galaxy-local
reference frame established by the calibration.

## Files

- KST_build_pattern_index.m — run once for a catalog. Builds a sorted angular
  pair index for the brightest 8,000 suitable stars, retaining essentially the
  complete catalog for verification. The index excludes ambiguous entries and
  extremely high-scatter entries according to adjustable settings.
- KST_solve_attitude.m — reusable function taking a detector Stars table or
  brightness-ranked Nx3 camera unit vectors plus the index.
- KST_run_attitude.m — runs synthetic tests and solves independent captured
  images using KST_all_frames.mat, writes output and plots identified stars.

The original detector and catalog files are not modified or bundled.

## Use

1. Put all three MATLAB files in the same working folder or MATLAB path.
2. Run KST_build_pattern_index.m and select your KST_star_catalog.csv. This
   creates KST_pattern_index.mat beside the CSV (or set outputMAT). Build again
   if the catalog or detector field of view changes. Use the actual vertical and
   horizontal FOV (20 deg each by default). The maximum pair angle accounts for
   the diagonal of the rectangular pinhole FOV, not just 20 deg.
3. Acquire an ordinary spacecraft-mounted camera image at arbitrary attitude.
   Run your existing KST_detect_stars.m script on these PNG captures and enable
   cfg.saveMAT = true. Make sure the detector pixel-to-ray FOV matches the actual
   camera. Use images not taken during calibration for an independent test.
4. Run KST_run_attitude.m. Select the index and the new KST_all_frames.mat.
   It first runs configurable synthetic trials (set runSyntheticTests=false to
   skip), then processes the real captures. It records status, match counts,
   camera-to-galaxy quaternion, angular residuals and diagnostics. It exports
   KST_attitude_summary.csv, KST_attitude_results.mat, and per-frame matches CSVs
   in an attitude subfolder beside the detection MAT file.

Direct use:

```matlab
load('KST_pattern_index.mat','index');
load('KST_all_frames.mat','results');
[sol,matches] = KST_solve_attitude(results(1).Stars,index);
if sol.Solved
    disp(sol.Quaternion_wxyz);
    disp(matches);
else
    disp(sol.Status);
end
```

Statistics and Machine Learning Toolbox is OPTIONAL: if available,
KDTreeSearcher/knnsearch accelerates nearest-neighbor queries. Otherwise a
base-MATLAB fallback uses a pre-sorted Cartesian coordinate and a bounded
Euclidean chord-distance search. This is slower, but does not require another
toolbox. The original image detector still requires Image Processing Toolbox.

## Algorithm

1. Use up to 80 bright, clean observed vectors, with candidate anchor pairs
   drawn from the brightest 20. The 6 deg minimum anchor separation avoids
   ill-conditioned two-vector orientation hypotheses.
2. Angular separation is rotation invariant. Binary-search the sorted pair
   index within +/-0.020 deg of the measured angle. Both permutations of each
   candidate reference pair are considered.
3. Two non-collinear correspondences define a candidate orientation using the
   TRIAD construction. Test six other observations against the full catalog at
   a 0.060 deg coarse gate; require at least three hits before refinement.
4. Verify all selected observations, enforce one-to-one correspondences, fit
   a proper rotation with SVD (Wahba's problem), then iteratively reduce the
   matching gate to 0.015 deg.
5. Require at least 12 matches and at least 25% of the selected observations,
   RMS angular residual <=0.008 deg, and sensible angular geometry. A similarly
   supported distinct solution is marked AMBIGUOUS instead of accepted. Search
   is bounded (45 seed pairs, 12,000 indexed pairs per query, max 30 refine
   candidates per pair, and a few extra seed pairs after strong lock). This is
   an engineering prototype, not a proof of uniqueness over all rotations.
   If no reliable solution is found, status is NO_SOLUTION and quaternion is NaN.

Use of brightness is restricted to ranking and initial selection, not exact
photometric ratios (the KSP sunset demonstrated why). MatchFraction is based on
selected stars (normally 80), not every detected star.

## Frames and quaternion convention

Catalog directions r and optical camera directions b are 3x1 numerical unit
vectors in the calibrated KSP/Unity axes. R_CameraToGalaxy is defined by

    r = R_CameraToGalaxy * b

For row vectors, A = B*R'. With H = A'*B and [U,S,V] = svd(H), the proper
rotation is U*diag([1 1 det(U*V')])*V'. Its inverse is the transpose.

Quaternion_wxyz = [w x y z], scalar-first, canonicalized to w>=0.
Quaternion_xyzw_Unity = [x y z w] for constructing a Unity Quaternion in the
same numerical axes. q and -q represent the same rotation. Boresight_Galaxy
is R(:,3) presented as a row. Longitudes are atan2d(X,Z) mod 360 and latitudes
are asind(Y), not Earth right ascension/declination. Do not mix these axes with
a separate right-handed astronomical reference frame without conversion.
This is optical **camera** attitude, not vessel attitude. If R_B<-C is the
known fixed camera-to-body mounting rotation, R_I<-B = R_I<-C * R_B<-C'.
Use the estimated result only when sol.Solved is true.

## Validation in this authoring environment

MATLAB and KSP execution are unavailable here, so the supplied MATLAB source has
not been run directly. An equivalent Python implementation using the uploaded
full catalog, SciPy KD-tree, the same pair/verification/SVD logic and matching
thresholds was exercised with:
- 183,564 eligible reference stars (one high-scatter entry removed), 8,000 seeds,
  1,985,914 unordered seed pairs.
- Eight random synthetic views, 70 catalog stars each, injected random ray
  noise of 7 arcsec per Cartesian component (renormalized), and 10 spurious
  observations: 8/8 solved, all 70 selected real observations matched; true
  attitude error 2.03–7.71 arcsec. These synthetic data originate from the
  same catalog and are not independent accuracy evidence.
- Earlier user-supplied compressed prograde2.webp and retrograde2.webp frames,
  reprocessed with an equivalent detector: respectively 68/80 and 73/80
  selected observations matched, 7.68 and 7.77 arcsec RMS angular residual.
  These are fitting residuals, not ground-truth attitude errors. No absolute
  attitude metadata was supplied for the images.

The full Python-equivalent solver ran in subsecond time with a prebuilt SciPy
KD-tree on these two examples; do not assume identical MATLAB performance.
Test the MATLAB package, especially if using the slower no-Statistics-Toolbox
fallback. If you can capture an independent camera image with a separately
logged ground-truth rotation for evaluation only, compare the quaternion error
using the relative rotation angle. Never feed ground truth into recognition.

## Tuning and next steps

If no solution, check FOV, image vertical axis, and skybox configuration first.
Then increase maxAnchorPairs or navigationStars (rebuild index), especially if
faint/star-poor regions lack both seed stars. Larger gates increase false
hypotheses: use conservative final verification. Disable automatic attitude
control whenever no reliable attitude solution is returned. Use an independent
truth log for comparison after scoring, and later implement tracking mode
(gyro-predicted attitude plus local matched-star update) rather than expensive
lost-in-space search on every frame.

This prototype does not command flight actuators and has no sensor noise model
or certified probability-of-false-identification guarantee.
