# Catatan geometri

Geometri BREP dibaca dari file FreeCAD dan diekspor sebagai STL berunit meter. Transformasi sumbu
yang digunakan adalah `(X_ros, Y_ros, Z_ros) = (Z_CAD, X_CAD, Y_CAD)` setelah menggeser origin
ke centerline robot dan tinggi sumbu roda. Dengan demikian sumbu depan robot menjadi `+X`.

Roda berada simetris pada `Y = +/- 0.0768 m`. Mesh roda dipecah dari mesh statis supaya dapat
terhubung ke `left_wheel_joint` dan `right_wheel_joint`. Sensor IR tambahan ditempatkan pada
`X = 0.158 m` dengan lima posisi `Y = +0.04, +0.02, 0, -0.02, -0.04 m`.
