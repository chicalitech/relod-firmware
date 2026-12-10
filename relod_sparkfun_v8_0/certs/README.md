# Device HTTPS trust roots

The bundle includes ISRG Root X1/X2, Amazon Root CA 1–4, and Google Trust Services R1, R3, and R4 (from the Mozilla-derived certifi bundle). Measurement uploads, authenticated display settings, OTA metadata, and binary downloads require a valid clock and verified HTTPS. Redirects are disabled. The device verifies the application size and SHA-256 before activation.

Check the deployed certificate chain before flashing hardware or changing the hostname. A trust-root change requires a firmware release before the old chain expires.
