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


--  A switchboard: points a port of a running component at one topic after another, from
--  outside, as a GUI that rewires a system would (or `crom remap`):
--
--      ros2 run crom_examples listener_ada &
--      ros2 run crom_examples talker_ada --ros-args -r chatter:=/chatter2 &
--      ros2 run crom_examples switchboard_ada /listener /chatter /chatter2 /chatter
--
--  The listener hears the talker only while its input points at /chatter2. At the end,
--  every port of the component goes back where it was declared.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Remote;

procedure Switchboard is

   use Ada.Command_Line;
   use Ada.Strings.Unbounded;
   use Ada.Text_IO;

   procedure Say (Node : String; Done : Crom.Remote.Remapped_Vectors.Vector; Back : Boolean) is
   begin
      for D of Done loop
         if Back then
            Put_Line (Node & ": " & To_String (D.Port) & " back to " & To_String (D.Now));
         else
            Put_Line (Node & ": " & To_String (D.Port) & " " & To_String (D.Before) & " -> " & To_String (D.Now));
         end if;
      end loop;
   end Say;

begin
   Crom.Init;
   if Argument_Count < 3 then
      Put_Line (Standard_Error, "usage: switchboard_ada <component> <port> <topic>...");
      Set_Exit_Status (2);
      return;
   end if;
   declare
      Node : constant String := Argument (1);
      Port : constant String := Argument (2);
   begin
      for C of Crom.Remote.Ports loop
         if To_String (C.Node) = Node then
            for P of C.Ports loop
               Put_Line (Node & ": " & To_String (P.Kind) & " " & To_String (P.Declared) & " -> "
                         & To_String (P.Current));
            end loop;
         end if;
      end loop;
      --  The whole plan checked first, where the component runs: nothing changes if any of it
      --  could not be done.
      for I in 3 .. Argument_Count loop
         declare
            Would : constant Crom.Remote.Remapped_Vectors.Vector := Crom.Remote.Check (Node, Port, Argument (I));
            pragma Unreferenced (Would);
         begin
            null;
         end;
      end loop;
      for I in 3 .. Argument_Count loop
         --  All or nothing, and done between two cycles of the component.
         Say (Node, Crom.Remote.Remap (Node, Port, Argument (I)), Back => False);
         delay 1.0;
      end loop;
      Say (Node, Crom.Remote.Reset (Node), Back => True);
   end;
exception
   when E : others =>
      Put_Line (Standard_Error, "switchboard: " & Ada.Exceptions.Exception_Message (E));
      Set_Exit_Status (1);
end Switchboard;
