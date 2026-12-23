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


--  A component written as a type derived from Crom.Component whose activities are its own
--  methods: `ros2 run crom_examples inheritance_activities_ada`.
--
--  Like inheritance_ada, with two activities instead of one step, each in a task CROM makes:
--
--      count,  10 Hz:   adds 1 to x
--      report,  1 Hz:   says x
--
--  One life cycle for both: `crom lifecycle set /my_crom_node deactivate` stops them.
--
--      inheritance_activities_ada        until Ctrl-C
--      inheritance_activities_ada 5      stop after 5 reports
--
--  `crom ps` shows /my_crom_node, /my_crom_node:count and /my_crom_node:report.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Long_Float_Text_IO;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Crom.Activities;
with Interfaces;

procedure Inheritance_Activities is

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

      type My_Crom_Node;

      --  The steps of its activities: parts of the node that call its methods.
      type Count_Step (Node : not null access My_Crom_Node) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Count_Step; C : in out Crom.Cycle);

      type Report_Step (Node : not null access My_Crom_Node) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Report_Step; C : in out Crom.Cycle);

      type My_Crom_Node is new Crom.Component with record
         --  Written by count and read by report, each in its task.
         X        : Long_Float := 1.0 with Atomic;
         Reports  : Interfaces.Unsigned_64 := 0;
         Counting : aliased Count_Step (My_Crom_Node'Access);
         Saying   : aliased Report_Step (My_Crom_Node'Access);
      end record;

      procedure Count (Node : in out My_Crom_Node; C : in out Crom.Cycle);
      procedure Report (Node : in out My_Crom_Node; C : in out Crom.Cycle);

   end My_Crom_Nodes;

   package body My_Crom_Nodes is

      --  Only count writes x: a load and a store are enough.
      procedure Count (Node : in out My_Crom_Node; C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         Node.X := Node.X + 1.0;
      end Count;

      procedure Report (Node : in out My_Crom_Node; C : in out Crom.Cycle) is
      begin
         Node.Log_Info ("report " & Image (Crom.Number (C)) & ", x = " & Image (Node.X));
         if Node.Reports > 0 and then Crom.Number (C) >= Node.Reports then
            Crom.Stop (C);
         end if;
      end Report;

      overriding procedure On_Step (H : in out Count_Step; C : in out Crom.Cycle) is
      begin
         Count (H.Node.all, C);
      end On_Step;

      overriding procedure On_Step (H : in out Report_Step; C : in out Crom.Cycle) is
      begin
         Report (H.Node.all, C);
      end On_Step;

   end My_Crom_Nodes;

   use My_Crom_Nodes;

   Node            : My_Crom_Node;
   None, Also      : Crom.Activities.Port_Set;
   Counter, Teller : aliased Crom.Activities.Activity;
   Reports         : Crom.Activities.Report_List (1 .. 2);
begin
   Crom.Init;
   if Ada.Command_Line.Argument_Count > 0 then
      begin
         Node.Reports := Interfaces.Unsigned_64'Value (Ada.Command_Line.Argument (1));
      exception
         when Constraint_Error => null;
      end;
   end if;
   Node.Create ("my_crom_node");
   Counter.Create (Node, "count", Crom.Hz (10.0), None, Node.Counting'Access);
   Teller.Create (Node, "report", Crom.Hz (1.0), Also, Node.Saying'Access);
   --  Both run until one ends (here, report): the other ends with it.
   Crom.Activities.Run
     (Node, (Counter'Unchecked_Access, Teller'Unchecked_Access), Crom.Activities.No_Sequences, Reports);
   Ada.Text_IO.Put_Line (Image (Reports (1).Steps) & " counts, " & Image (Reports (2).Steps) & " reports");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "inheritance_activities: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Inheritance_Activities;
