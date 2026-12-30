# Clearance regression protocol

Parent release 8599fbe. Freeze the ordered inputs before running. Use the original generated Phase 14 simulator checker and require the same checksum, 1.2 m moving-box clearance, barrier, contact, altitude and state gates. The only controller change concerns the lateral choice after committing to a verified escape, with both sides clear and at least three clearance radii to the approaching plane.

Run p456 three times consecutively, then p441 and p198 (two closest passing footpaths with opposite offsets), p067 (closest courtyard) and p095 (closest delivery). Stop at the first scored failure or incomplete attempt. Preserve every result. These are targeted repeats of known cases on a different build. They never replace original results or establish performance on a new holdout.
