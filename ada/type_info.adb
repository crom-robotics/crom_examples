--  Copyright 2026 Intelligent Robotics Lab
--
--  Licensed under the Apache License, Version 2.0 (the "License");
--  you may not use this file except in compliance with the License.
--  You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
--  Unless required by applicable law or agreed to in writing, software
--  distributed under the License is distributed on an "AS IS" BASIS,
--  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
--  See the License for the specific language governing permissions and
--  limitations under the License.

--  The message types installed, and the text of one: `ros2 run crom_examples type_info_ada [TYPE]`.
--
--  It asks the core what is installed (JSON, printed as it comes) and the definition of a
--  type as ROS 2 bags keep it (D-125), with no package generated for it.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Text_IO;
with Crom.Generic_Topics;

procedure Type_Info is
   function Asked return String is
     (if Ada.Command_Line.Argument_Count > 0 then Ada.Command_Line.Argument (1) else "std_msgs/msg/Header");
   Installed : constant String := Crom.Generic_Topics.Installed_Types;
begin
   Crom.Init;
   Ada.Text_IO.Put_Line ("installed:" & Natural'Image (Installed'Length) & " bytes of JSON");
   Ada.Text_IO.Put (Crom.Generic_Topics.Type_Definition (Asked));
exception
   when E : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "type_info: " & Ada.Exceptions.Exception_Message (E));
      Ada.Command_Line.Set_Exit_Status (1);
end Type_Info;
