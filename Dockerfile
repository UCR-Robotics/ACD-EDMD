# ACD-EDMD (Shi & Karydis, RA-L 2022) - headless GNU Octave demo, CPU only.
#
# Runs docker/acd_edmd_demo.m: for the simulated differential drive robot and
# the 2R arm it fits the Koopman operator with the upstream code
# (initialization.m / predictionEDMD.m / doubleV.m, bundled INPUTS.mat) for
# ACD-EDMD and for EDMD with 2nd-order Hermite polynomials, then predicts the
# paper's validation and generalization trajectories (circle input
# u = [12.1369, 6.7310] rad/s; arm torque tau = [-1, 0] Nm) and prints the MSE
# table. The repository ships no evaluation script; the demo adds it.
# EDMD-DL (neural network training) and SINDy (MATLAB lasso + arguments block)
# are not run.
#
# Build (from the repository root):
#   docker build -t acd-edmd:demo .
# Run (about 1 min; prints "[demo] RESULT: PASS|FAIL", exit code 0|1):
#   docker run --rm acd-edmd:demo
# Keep the result table as CSV:
#   docker run --rm -e ACD_OUT=/out -v "$PWD/out":/out acd-edmd:demo
FROM gnuoctave/octave:9.4.0

WORKDIR /opt/ACD-EDMD
COPY --chown=1000:1000 . /opt/ACD-EDMD

# non-root user "ubuntu" (uid 1000) that ships with the base image
USER 1000
CMD ["octave-cli", "docker/acd_edmd_demo.m"]
