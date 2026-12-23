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


--  A component written as a type derived from Crom.Component: `ros2 run crom_examples inheritance_ada`.
--
--  My_Crom_Node extends Crom.Component with x, and its primitive Step runs at 10 Hz:
--
--      inheritance_ada          until Ctrl-C
--      inheritance_ada 50       stop after 50 cycles

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Long_Float_Text_IO;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Crom;
with Interfaces;

procedure Inheritance is

   use type Interfaces.Unsigned_64;

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));

   function Image (X : Long_Float) return String is
      Text : String (1 .. 32);
   begin
      Ada.Long_Float_Text_IO.Put (Text, X, Aft => 1, Exp => 0);
      return Ada.Strings.Fixed.Trim (Text, Ada.Strings.Left);
   end Image;

   --  The type and its methods (in a package, so that they are its primitives).
   package My_Crom_Nodes is

      type My_Crom_Node is new Crom.Component with record
         X : Long_Float := 1.0;
      end record;

      procedure Step (Node : in out My_Crom_Node; C : in out Crom.Cycle);

   end My_Crom_Nodes;

   package body My_Crom_Nodes is

      procedure Step (Node : in out My_Crom_Node; C : in out Crom.Cycle) is
      begin
         Node.X := Node.X + 1.0;
         if Crom.Number (C) mod 10 = 0 then
            Node.Log_Info ("cycle " & Image (Crom.Number (C)) & ", x = " & Image (Node.X));
         end if;
      end Step;

   end My_Crom_Nodes;

   use My_Crom_Nodes;

   Node   : My_Crom_Node;
   Cycles : Natural := 0;
   Report : Crom.Run_Report;

   --  What the run calls: the Step of Node.
   procedure Node_Step (C : in out Crom.Cycle) is
   begin
      Step (Node, C);
   end Node_Step;

   procedure Run is new Crom.Run_Alone (Node_Step);
begin
   Crom.Init;
   if Ada.Command_Line.Argument_Count > 0 then
      begin
         Cycles := Natural'Value (Ada.Command_Line.Argument (1));
      exception
         when Constraint_Error => null;
      end;
   end if;
   Node.Create ("my_crom_node");
   Run (Node, (Period => 0.1, Max_Cycles => Cycles, others => <>), Report);
   Ada.Text_IO.Put_Line (Image (Report.Steps) & " steps, " & Image (Report.Deadline_Misses) & " late");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "inheritance: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Inheritance;
