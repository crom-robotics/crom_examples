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

--  What the system costs, look after look (D-154): each machine, its CROM processes and their
--  cycles, as `crom usage --json` says it. A tool that draws charts (Crom Manager's Dashboard)
--  reads this; here each look is printed as the JSON text the core gives.
--
--     ros2 run crom_examples rover lidar &
--     ros2 run crom_examples usage_watch_ada 3
--
--  Rates need two looks: the first says null for them, never zero.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Maps;
with Ada.Text_IO;
with Crom.Manage;

procedure Usage_Watch is
   --  Without its last end of line: that of Put_Line.
   function Line (Text : String) return String is
     (Ada.Strings.Fixed.Trim (Text, Ada.Strings.Maps.Null_Set, Ada.Strings.Maps.To_Set (ASCII.LF)));

   Looks : Natural := 3;
   Watch : Crom.Manage.System_Watch;
begin
   Crom.Init;
   begin
      if Ada.Command_Line.Argument_Count > 1 then
         Looks := 0;
      elsif Ada.Command_Line.Argument_Count = 1 then
         Looks := Natural'Value (Ada.Command_Line.Argument (1));
      end if;
   exception
      when Constraint_Error =>
         Looks := 0;
   end;
   if Looks = 0 then
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "usage: usage_watch_ada [looks]");
      Ada.Command_Line.Set_Exit_Status (2);
      return;
   end if;
   --  A watch of the domain of the environment: no component of its own.
   Watch.Create;
   for Look in 1 .. Looks loop
      if Look > 1 then
         delay 1.0;
      end if;
      Ada.Text_IO.Put_Line (Line (Watch.Usage));
      Ada.Text_IO.Flush;
   end loop;
exception
   when E : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "usage_watch: " & Ada.Exceptions.Exception_Message (E));
      Ada.Command_Line.Set_Exit_Status (1);
end Usage_Watch;
