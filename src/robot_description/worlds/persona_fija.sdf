<?xml version="1.0" ?>
<!-- Persona quieta en el pasillo, sobre la ruta (primera recta).
     No se mueve sola: el operador la quita con ros_gz_sim remove
     (entity_name persona_fija). Es deterministica: no depende del
     reloj real ni del RTF de la simulacion. -->
<sdf version="1.8">
  <model name="persona_fija">
    <static>true</static>
    <link name="cuerpo_persona">
      <pose>4.50 -0.25 0.75 0 0 0</pose>
      <collision name="col">
        <geometry>
          <cylinder>
            <radius>0.10</radius>
            <length>1.50</length>
          </cylinder>
        </geometry>
      </collision>
      <visual name="vis">
        <cast_shadows>false</cast_shadows>
        <geometry>
          <cylinder>
            <radius>0.10</radius>
            <length>1.50</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.85 0.40 0.10 1</ambient>
          <diffuse>0.90 0.45 0.15 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>