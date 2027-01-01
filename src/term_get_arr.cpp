//============================================================================================================
// C O P Y R I G H T
//------------------------------------------------------------------------------------------------------------
/// \copyright (C) 2022 Robert Bosch GmbH. All rights reserved.
//============================================================================================================
/// @file

#include "term_get_arr.h"
#include "term_array.h"
#include "static_helper.h"
#include "parser.h"

using namespace vfm;

const OperatorStructure TermGetArr::my_struct(OutputFormatEnum::prefix, AssociativityTypeEnum::left, OPNUM_GET_ARR, PRIO_GET_ARR, SYMB_GET_ARR, false, false);

TermGetArr::TermGetArr(const std::vector<std::shared_ptr<Term>>& vt) : Term(vt) {}
TermGetArr::TermGetArr(const std::shared_ptr<Term> var, const std::shared_ptr<Term> idx) : TermGetArr(std::vector<std::shared_ptr<Term>>{var, idx}) {}
TermGetArr::TermGetArr(const std::string& var_name, const std::shared_ptr<Term> idx, const std::shared_ptr<DataPack> d) : TermGetArr(getArrAddress(var_name, d), idx) {}

bool vfm::TermGetArr::isTermGetArr() const
{
   return true;
}

std::shared_ptr<TermGetArr> vfm::TermGetArr::toGetArrIfApplicable()
{
   return std::dynamic_pointer_cast<TermGetArr>(this->shared_from_this());
}

OperatorStructure TermGetArr::getOpStruct() const
{
   return TermGetArr::my_struct;
}

float TermGetArr::eval(const std::shared_ptr<DataPack>& varVals, const std::shared_ptr<FormulaParser> parser, const bool suppress_sideeffects)
{
   if (useAssembly(varVals, suppress_sideeffects)) return assembly_->eval();

   int address = getOperands()[0]->eval(varVals, parser, suppress_sideeffects);
   int index = getOperands()[1]->eval(varVals, parser, suppress_sideeffects);

   return varVals->getArrayVal(address, index);
}

std::shared_ptr<Term> TermGetArr::copy(const std::shared_ptr<std::map<std::shared_ptr<Term>, std::shared_ptr<Term>>> already_copied) {
   std::shared_ptr<Term> ptr(new TermGetArr(getOperands()[0]->copy(already_copied), getOperands()[1]->copy(already_copied)));
   ptr->setChildrensFathers(false, false);
   return ptr;
}

bool vfm::TermGetArr::hasSideeffectsThis() const
{
   return false;
}

bool vfm::TermGetArr::isOverallConstant(
   const std::shared_ptr<std::vector<int>> non_const_metas,
   const std::shared_ptr<std::set<std::shared_ptr<MathStruct>>> visited)
{
   return false;
}

std::string vfm::TermGetArr::getArrName(const std::shared_ptr<DataPack> d, const std::shared_ptr<FormulaParser> parser) const
{
   return d->getNameOf(getOperandsConst().at(0)->eval(d, parser, true));
}

void vfm::TermGetArr::changeArrToSet(const std::string& var_name, const std::shared_ptr<DataPack> d)
{
   getOperands()[0] = _val(d->getAddressOf(var_name));
}

std::shared_ptr<Term> TermGetArr::getArrAddress(const std::string& var_name, const std::shared_ptr<DataPack> d)
{
   return _val(d->getAddressOf(var_name));
}
