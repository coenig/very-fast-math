//============================================================================================================
// C O P Y R I G H T
//------------------------------------------------------------------------------------------------------------
/// \copyright (C) 2022 Robert Bosch GmbH. All rights reserved.
//============================================================================================================
/// @file

#include "term_print.h"
#include "parser.h"
#include "meta_rule.h"

using namespace vfm;

const OperatorStructure TermPrint::my_struct(OutputFormatEnum::prefix, AssociativityTypeEnum::left, OPNUM_PRINT, PRIO_PRINT, SYMB_PRINT, false, false);

OperatorStructure TermPrint::getOpStruct() const
{
   return my_struct;
}

float TermPrint::eval(const std::shared_ptr<DataPack>& varVals, const std::shared_ptr<FormulaParser> parser, const bool suppress_sideeffects)
{
   if (useAssembly(varVals, suppress_sideeffects)) return assembly_->eval();

   float beg = getOperands()[0]->eval(varVals, parser, suppress_sideeffects);
   int len = getOperands()[1]->eval(varVals, parser, suppress_sideeffects);

   return print(*varVals, beg, len);
}

float TermPrint::print(const DataPack& data, const float beg, const int len)
{
   if (len >= 0) {
      for (int i = beg; i < beg + len; i++) {
         const auto& val = data.getVfmMemory();
         std::cout << (char) val.at(i);
      }
   }
   else {
      std::cout << beg;
   }

   return beg;
}

TermPrint::TermPrint(const std::vector<std::shared_ptr<Term>>& opds) : Term(opds)
{
}

vfm::TermPrint::TermPrint(const std::shared_ptr<Term> opd1, const std::shared_ptr<Term> opd2) : TermPrint(std::vector<std::shared_ptr<Term>>{opd1, opd2})
{
}

std::shared_ptr<Term> TermPrint::copy(const std::shared_ptr<std::map<std::shared_ptr<Term>, std::shared_ptr<Term>>> already_copied) {
   return copySimple<TermPrint>(already_copied);
}

std::set<MetaRule> vfm::TermPrint::getSimplificationRules(const std::shared_ptr<FormulaParser> parser) const
{
   std::set<MetaRule> vec = MathStruct::getSimplificationRules(parser);

   vec.insert(MetaRule(_print(_vara(), _varb()), _val0(), SIMPLIFICATION_STAGE_MAIN, { {_vara(), ConditionType::has_no_sideeffects }, {_varb(), ConditionType::is_constant_0 } })); // Just return 0 on empty string.

   return vec;
}

bool vfm::TermPrint::isTermPrint() const
{
   return true;
}
